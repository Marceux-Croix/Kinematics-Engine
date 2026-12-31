//! Takes over the work of the helps that runs beside the control loop, and keeps the result.

use super::*;
use crate::helps::{
    Candidate, carry, carry_shapes, look,
    numbers::motor_ranges,
    recording::Recording,
    solve::{Job as Calculation, Solved, solve},
    store::Kept,
};
use std::{sync::Arc, sync::mpsc, thread};
use vision::Steady;

impl Arm {
    /// Goes on with the helps: ends a look that cannot start, takes over a finished
    /// calculation, starts the next one and saves what changed.
    pub(super) fn follow_helps(&mut self) {
        if self.helps.returning.is_some()
            && self.running != Some(Purpose::Help)
            && !self.planner.is_busy()
        {
            self.helps.returning = None;
            self.notice.get_or_insert_with(|| {
                "The joint was not looked at, because the machine did not reach its start position."
                    .into()
            });
        }
        self.take_calculation();
        if self.helps.job.is_none() && self.helps.stale && self.learning.is_none() {
            self.calculate();
        }
        if self.changed {
            self.keep();
        }
    }

    /// The machine stands at the start position: the look begins.
    pub(super) fn start_look(&mut self) {
        let (Some(motor), Some(recording)) =
            (self.helps.returning.take(), self.helps.recording.clone())
        else {
            return;
        };
        self.drafts.clear();
        self.watch.watch(false);
        let cameras = self.cameras.iter().cloned();
        let cameras = cameras.map(|camera| Box::new(camera) as Box<dyn Camera>);
        let setup = Setup {
            bus: self.bus.clone(),
            cameras: cameras.collect(),
            blocks: vec![],
            plugins: self.plugins.clone(),
            following: self.following.clone(),
            record_pictures: self.record_pictures,
        };
        let ranges = match &self.knowledge.model {
            Some(model) => motor_ranges(model, &recording.motors),
            None => return,
        };
        self.helps.looking = Some(motor.clone());
        self.learning = Some((look::start(setup, recording, motor, ranges), 0.0));
    }

    /// The look ended. The machine is calculated from the old and the new pictures.
    pub(super) fn looked(&mut self, recording: Recording, steady: Vec<Steady>) {
        let Some(motor) = self.helps.looking.take() else {
            return;
        };
        self.helps.candidate = Some(Candidate {
            recording: Arc::new(recording),
            steady,
            motor,
        });
        self.helps.stale = true;
        self.changed = true;
    }

    fn calculate(&mut self) {
        self.helps.stale = false;
        let candidate = self.helps.candidate.as_ref();
        let recording = candidate
            .map(|c| c.recording.clone())
            .or_else(|| self.helps.recording.clone());
        let (Some(recording), Some(before)) = (recording, self.knowledge.model.clone()) else {
            return;
        };
        let base = self.helps.base.clone();
        let job = Calculation {
            recording,
            base: base.filter(|_| candidate.is_none()),
            facts: self.helps.facts.clone(),
            before,
        };
        let (tell, told) = mpsc::channel();
        thread::spawn(move || {
            let _ = tell.send(solve(job));
        });
        self.helps.job = Some(told);
    }

    /// A new model is taken over only while nothing moves in the joints of the old one.
    fn take_calculation(&mut self) {
        let quiet = self.mover.is_resting()
            && !self.planner.is_busy()
            && self.mode != Mode::Guiding
            && self.learning.is_none();
        let Some(job) = self.helps.job.as_ref().filter(|_| quiet) else {
            return;
        };
        let answer = match job.try_recv() {
            Ok(answer) => answer,
            Err(mpsc::TryRecvError::Empty) => return,
            Err(mpsc::TryRecvError::Disconnected) => Err("the calculation ended early".into()),
        };
        self.helps.job = None;
        // Something changed meanwhile, so another calculation follows.
        if self.helps.stale {
            return;
        }
        self.changed = true;
        match answer {
            Ok(solved) => self.apply(solved),
            Err(reason) => {
                self.helps.candidate = None;
                self.notice = Some(format!("The machine was not calculated again: {reason}."));
            }
        }
    }

    fn apply(&mut self, solved: Solved) {
        let Some(old) = self.knowledge.model.clone() else {
            return;
        };
        let candidate = self.helps.candidate.take();
        if let Some(candidate) = &candidate {
            self.helps.looked.insert(candidate.motor.clone());
            if known(&solved.model) < known(&old) {
                self.notice = Some(
                    "The second look learned fewer joints, so the earlier model stays.".into(),
                );
                self.helps.stale = !self.helps.facts.is_empty();
                return;
            }
        }
        let mut model = solved.model;
        let from = self.helps.placement.as_ref();
        let from = from.unwrap_or(&solved.placement);
        // The boxes and the floor would land in a wrong place.
        if !from.is_comparable(&solved.placement) {
            self.notice = Some("No camera has a place in both models, so nothing changed.".into());
            return;
        }
        // Read before the boxes move.
        let views = candidate
            .as_ref()
            .map(|candidate| &candidate.recording.views);
        let views = views.map(|views| crate::draft_model::present(&model.cameras, views));
        if let Some(None) = views {
            self.notice = Some("A camera has no place, so nothing changed.".into());
            return;
        }
        carry::settings(&old, from, &mut model, &solved.placement);
        carry_shapes::shapes(&old, from, &mut model, &solved.placement);
        carry::space(
            &mut self.knowledge.boxes,
            &mut self.knowledge.floor,
            from,
            &solved.placement,
        );
        match candidate.zip(views.flatten()) {
            Some((candidate, cameras)) => {
                model.cameras = cameras;
                self.watch.learned(candidate.steady);
                self.bumped.clear();
                self.notice = Some(found(&old, &model));
            }
            None => carry::cameras(&old, from, &mut model, &solved.placement),
        }
        self.recorder.model("helps", &model);
        self.helps.recording = Some(solved.recording);
        self.helps.base = Some(solved.base);
        self.helps.placement = Some(solved.placement);
        if solved.lost > 0 {
            self.notice = Some(format!(
                "Facts about joints that the new model does not have were removed: {}.",
                solved.lost
            ));
        }
        self.helps.facts = solved.facts;
        self.helps.take_verdicts(solved.verdicts);
        // Plans and places of the old model do not count for the new one.
        self.desk.problem = None;
        self.preview = Some(Preview::default());
        self.set_model(model);
    }

    /// Gives the learned model and the helps to the writer of the saved file.
    fn keep(&mut self) {
        let (Some(keeper), Some(model)) = (&self.helps.keeper, &self.knowledge.model) else {
            return;
        };
        if !self.knowledge.learned {
            return;
        }
        match Kept::new(model) {
            Ok(mut kept) => {
                kept.boxes.clone_from(&self.knowledge.boxes);
                kept.floor = self.knowledge.floor;
                kept.reference.clone_from(&self.knowledge.reference);
                kept.recording.clone_from(&self.helps.recording);
                kept.placement.clone_from(&self.helps.placement);
                kept.facts.clone_from(&self.helps.facts);
                kept.looked.clone_from(&self.helps.looked);
                kept.touched = self.helps.touched;
                kept.start_look.clone_from(&self.zero.start);
                keeper.keep(kept);
            }
            Err(error) => eprintln!("The learned model was not saved: {error}"),
        }
    }
}

fn known(model: &Mechanism) -> usize {
    model.joints.iter().filter(|j| j.axis.is_known()).count()
}

/// What the second look changed, in words for the user.
fn found(old: &Mechanism, new: &Mechanism) -> String {
    format!(
        "The second look is done: {} of {} joints are known, before it was {}.",
        known(new),
        new.joints.len(),
        known(old)
    )
}
