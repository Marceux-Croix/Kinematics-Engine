//! The commands of the optional helps: a second look at a joint, and facts from the person.

use super::*;
use crate::helps::{
    Helps,
    facts::{Fact, USUAL_ERROR},
    numbers::motor_of,
    store,
};
use crate::zero::Trust;
use protocol::Relation;
use std::path::PathBuf;

/// A motor that no joint of the model uses may be this far from its start position.
pub(super) const AT_START: f64 = 0.01;

fn is_positive(number: f64) -> bool {
    number.is_finite() && number > 0.0
}

impl Arm {
    /// Goes back to the start position of the learning on a planned way. Then the look at
    /// the joint starts. It moves motors.
    pub(super) fn look_at_joint(&mut self, joint: usize) -> Done {
        self.may_drive()?;
        if !self.mover.is_resting() || self.planner.is_busy() || self.desk.is_recording() {
            return Err("Wait until the machine rests.".into());
        }
        let model = self.helps_model()?;
        if joint >= model.joints.len() {
            return Err("There is no such joint.".into());
        }
        let motor = motor_of(model, joint)
            .ok_or("No motor moves this joint, so it cannot be looked at alone.")?
            .0
            .clone();
        let recording = self.helps.recording.clone().expect("checked above");
        let goals: Option<Vec<_>> = recording
            .motors
            .iter()
            .zip(recording.start())
            .map(|(name, at)| {
                let known = self.motors.iter().any(|m| m.id.0 == *name);
                known.then(|| (name.clone(), *at))
            })
            .collect();
        let goals = goals.ok_or("These are not the motors of the learning. Learn again.")?;
        self.is_reachable(&goals, AT_START)?;
        let action = Action::Pose {
            motors: goals.into_iter().collect(),
        };
        let sequence = Sequence {
            name: String::new(),
            model: fingerprint(model),
            steps: vec![Step {
                name: String::new(),
                action,
            }],
        };
        self.plan(Purpose::Help, sequence)?;
        self.helps.returning = Some(motor);
        Ok(())
    }

    /// Fails when a motor is away from these positions that the planner cannot bring back. It can
    /// move only the motors that move a part of the model.
    pub(super) fn is_reachable(&self, goals: &[(String, f64)], near: f64) -> Done {
        let model = self.knowledge.model.as_ref().ok_or(NOT_LEARNED)?;
        let positions = self.motor_positions()?;
        for (name, start) in goals {
            let modeled = model.actuation.terms.iter().any(|t| t.motor.0 == *name);
            let at = self.motors.iter().position(|m| m.id.0 == *name);
            let off = at.map_or(0.0, |at| (positions[at] - start).abs());
            if !modeled && off > near {
                return Err(format!(
                    "No free way back is known: motor {name} moves no part of the model and is not at its start position."
                ));
            }
        }
        Ok(())
    }

    /// The learned model, when the helps can work with it.
    pub(super) fn helps_model(&self) -> Result<&Mechanism, String> {
        if self.learning.is_some() {
            return Err(LEARNING.into());
        }
        let model = self.knowledge.model.as_ref().ok_or(NOT_LEARNED)?;
        match self.helps.recording {
            Some(_) => Ok(model),
            None => Err("This model has no stored recording. Learn the machine again.".into()),
        }
    }

    /// Checks that both joints exist, differ and turn.
    fn two_joints(&self, joints: [usize; 2], must_turn: bool) -> Done {
        let model = self.helps_model()?;
        let [Some(a), Some(b)] = joints.map(|joint| model.joints.get(joint)) else {
            return Err("There is no such joint.".into());
        };
        if joints[0] == joints[1] {
            return Err("Choose two different joints.".into());
        }
        let slides = |joint: &mechanism::Joint| joint.kind.value == mechanism::JointKind::Sliding;
        if must_turn && (slides(a) || slides(b)) {
            return Err("A sliding joint has no line to measure from.".into());
        }
        Ok(())
    }

    pub(super) fn add_length(
        &mut self,
        joints: [usize; 2],
        millimeters: f64,
        error: Option<f64>,
    ) -> Done {
        self.two_joints(joints, true)?;
        let error = error.unwrap_or(USUAL_ERROR);
        if !is_positive(millimeters) || !is_positive(error) {
            return Err("The length and its error must be more than zero.".into());
        }
        self.helps.facts.set_length(joints, millimeters, error);
        self.facts_changed();
        Ok(())
    }

    /// The size of the machine from one length. With a recording, the length is also a fact.
    pub(super) fn set_length(&mut self, joints: [usize; 2], millimeters: f64) -> Done {
        if self.learning.is_some() {
            return Err(LEARNING.into());
        }
        let model = self.knowledge.model.as_mut().ok_or(NOT_LEARNED)?;
        model
            .set_measured(joints.map(JointId), millimeters)
            .map_err(|error| error.to_string())?;
        // A new size removed the weights.
        self.weighing.report = None;
        self.changed = true;
        if self.helps.recording.is_some() {
            self.helps
                .facts
                .set_length(joints, millimeters, USUAL_ERROR);
            self.facts_changed();
        }
        Ok(())
    }

    pub(super) fn add_relation(
        &mut self,
        joints: [usize; 2],
        relation: Relation,
        tolerance: Option<f64>,
    ) -> Done {
        self.two_joints(joints, relation == Relation::Meeting)?;
        if tolerance.is_some_and(|tolerance| !is_positive(tolerance)) {
            return Err("The tolerance must be more than zero.".into());
        }
        self.helps.facts.add(Fact::Relation {
            joints,
            relation,
            tolerance,
        });
        self.facts_changed();
        Ok(())
    }

    /// Records where the motors stand as a touch of a mark. It moves nothing.
    pub(super) fn add_touch(
        &mut self,
        joint: usize,
        mark: Option<u32>,
        error: Option<f64>,
    ) -> Done {
        if joint >= self.helps_model()?.joints.len() {
            return Err("There is no such joint.".into());
        }
        let error = error.unwrap_or(USUAL_ERROR);
        if !is_positive(error) {
            return Err("The error must be more than zero.".into());
        }
        if !self.mover.is_resting() {
            return Err("Wait until the machine rests.".into());
        }
        self.knows_its_place()?;
        let recording = self.helps.recording.clone().expect("checked above");
        let positions = self.motor_positions()?;
        let motors: Option<Vec<f64>> = recording
            .motors
            .iter()
            .map(|name| {
                let at = self.motors.iter().position(|m| m.id.0 == *name)?;
                positions.get(at).copied()
            })
            .collect();
        let motors = motors.ok_or("These are not the motors of the learning. Learn again.")?;
        self.helps.facts.touch(mark, joint, motors, error)?;
        self.facts_changed();
        Ok(())
    }

    pub(super) fn remove_fact(&mut self, id: u32) -> Done {
        self.helps_model()?;
        self.helps.facts.remove(id)?;
        self.facts_changed();
        Ok(())
    }

    pub(super) fn facts_changed(&mut self) {
        self.helps.changed_facts();
        self.changed = true;
    }

    /// Keeps the learned model in this file from now on, and takes over what it holds.
    pub fn keep_in(&mut self, path: PathBuf) {
        match store::load(&path) {
            Ok(Some(kept)) => {
                if let Err(reason) = self.restore(kept) {
                    self.notice = Some(format!("The saved model was not loaded: {reason}."));
                }
            }
            Ok(None) => {}
            Err(error) => {
                // The file stays as it is, so that nothing in it is lost.
                self.notice = Some(format!("The saved model was not loaded: {error}."));
                return;
            }
        }
        self.helps.keeper = Some(store::Keeper::start(path));
    }

    fn restore(&mut self, kept: store::Kept) -> Result<(), String> {
        let model = kept.model()?;
        let has = |name: &str| self.motors.iter().any(|motor| motor.id.0 == name);
        if !model.actuators.iter().all(|a| has(&a.address.0)) {
            return Err("it belongs to a machine with other motors".into());
        }
        self.knowledge = Knowledge {
            model: None,
            learned: true,
            boxes: kept.boxes,
            floor: kept.floor,
            reference: kept.reference,
        };
        self.set_model(model);
        // Without the first pictures, a moved camera would not be noticed.
        if let Some(first) = kept.start_look.as_ref().and_then(|s| s.first_pictures()) {
            self.watch.learned(first);
        }
        self.zero.restored(kept.start_look);
        self.helps = Helps {
            recording: kept.recording,
            placement: kept.placement,
            facts: kept.facts,
            looked: kept.looked,
            touched: kept.touched,
            ..Helps::default()
        };
        // The verdicts are calculated again.
        self.helps.stale = !self.helps.facts.is_empty();
        if self.zero.can_look()
            && let Err(why) = self.look_here(false)
        {
            self.zero.trust = Trust::Unknown(why);
        }
        Ok(())
    }
}
