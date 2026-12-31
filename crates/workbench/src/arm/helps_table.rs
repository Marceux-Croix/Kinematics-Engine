//! The command that touches the table, and what the run gives.

use super::*;
use crate::{
    helps::contacts::{self, Motors},
    knowledge::lowest,
    limits::joints,
};
use touch::{Report, TouchError};

impl Arm {
    /// The height above which the space around the machine is free: the lowest place that it
    /// reached while it learned. A box that the user marked stands above the table, and the run
    /// does not look for boxes, so then there is none.
    pub(super) fn free_height(&self) -> Result<f64, String> {
        if !self.knowledge.boxes.is_empty() {
            return Err("Boxes are marked, so something is near the machine. The table is touched only when nothing but the table is near. Remove the boxes.".into());
        }
        let unknown =
            "The program does not know how low the machine can safely go. Learn the machine again.";
        self.knowledge.floor.ok_or_else(|| unknown.into())
    }

    /// Touches the table on a thread beside the control loop. It moves motors.
    pub(super) fn touch_table(&mut self, only_the_table_is_near: bool) -> Done {
        if !only_the_table_is_near {
            return Err("Confirm first that only the table is near the machine.".into());
        }
        self.may_drive()?;
        if !self.mover.is_resting() || self.planner.is_busy() || self.desk.is_recording() {
            return Err("Wait until the machine rests.".into());
        }
        let model = self.helps_model()?.clone();
        let recording = self.helps.recording.as_ref().expect("checked above");
        let known = |name: &String| self.motors.iter().any(|m| m.id.0 == *name);
        if !recording.motors.iter().all(known) {
            return Err("These are not the motors of the learning. Learn again.".into());
        }
        touch::tip_link(&model).map_err(|reason| contacts::refusal(&reason))?;
        let free_above = self.free_height()?;
        self.halt();
        self.notice = None;
        self.drafts.clear();
        self.watch.watch(false);
        self.helps.touching = true;
        let run = table::Run {
            bus: self.bus.clone(),
            model,
            free_above,
            contacts: self.touch_contacts,
        };
        self.learning = Some((table::start(run), 0.0));
        Ok(())
    }

    /// The run ended. Enough contacts become a fact, and otherwise nothing changes.
    pub(super) fn touched(&mut self, result: Result<Report, TouchError>) {
        if !std::mem::take(&mut self.helps.touching) {
            return;
        }
        // An error means that nothing moved.
        if let Ok(report) = &result {
            let contacts = report.contacts.iter();
            self.lower_floor(contacts.map(|contact| contact.motors.clone()).collect());
        }
        // Tried once, so the advice goes on to the next help.
        self.helps.touched = true;
        self.changed = true;
        let outcome = result
            .map_err(|reason| contacts::refusal(&reason))
            .and_then(|report| self.table_fact(&report));
        match outcome {
            Ok((fact, words)) => {
                self.helps.facts.set_table(fact);
                self.facts_changed();
                self.notice = Some(words);
            }
            Err(reason) => self.notice = Some(reason),
        }
        // When the safety process stopped the machine, its reason says more.
        if let (Mode::Stopped, Some(reason)) = self.bus.mode()
            && let Some(notice) = &mut self.notice
        {
            notice.push(' ');
            notice.push_str(&reason);
        }
    }

    /// The floor means that the machine has never been below it. A run takes the machine down
    /// to the table, so the floor goes down too. Without this, the planner would see the machine
    /// inside the floor and refuse every move. `contacts` are motor positions in the order of
    /// the model.
    pub(super) fn lower_floor(&mut self, contacts: Vec<Vec<f64>>) {
        let (Some(model), Some(floor)) = (&self.knowledge.model, self.knowledge.floor) else {
            return;
        };
        let poses = contacts.iter().map(|motors| joints(model, motors));
        let touched = lowest(model, poses);
        // The pose where the machine now stands must be free, with the space that plans keep.
        let here = self
            .present()
            .ok()
            .and_then(|here| lowest(model, [here].into_iter()));
        let here = here.map(|height| height - 1.1 * clearance(model));
        let new = [touched, here].into_iter().flatten().fold(floor, f64::min);
        self.knowledge.floor = Some(new);
        self.desk.problem = None;
        self.changed = true;
    }

    fn table_fact(&self, report: &Report) -> Result<(crate::helps::facts::Fact, String), String> {
        let (Some(model), Some(recording)) = (&self.knowledge.model, &self.helps.recording) else {
            return Err("The model changed during the run. Nothing changed.".into());
        };
        let names: Vec<_> = model
            .actuators
            .iter()
            .map(|actuator| actuator.address.0.clone())
            .collect();
        let positions = self.motor_positions()?;
        let now: Option<Vec<f64>> = recording
            .motors
            .iter()
            .map(|name| {
                let at = self.motors.iter().position(|m| m.id.0 == *name)?;
                positions.get(at).copied()
            })
            .collect();
        let motors = Motors {
            model: &names,
            recording: &recording.motors,
            now: &now.ok_or("These are not the motors of the learning. Learn again.")?,
        };
        // With one millimeter for each unit, the error stays in units of the model.
        contacts::fact(report.surface(1.0), report.ended.clone(), &motors)
    }
}
