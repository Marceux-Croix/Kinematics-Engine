//! Which job moves the machine on its own, for the state report.

use super::*;
use crate::helps::numbers::motor_of;
use protocol::Job;

impl Arm {
    pub(super) fn job(&self) -> Option<Job> {
        if let Some(running) = &self.weighing.running {
            return Some(Job::WeighParts {
                joint: running.joint,
                ask: running.ask,
            });
        }
        if self.helps.touching {
            return Some(Job::TouchTable);
        }
        let looked_at = self.helps.looking.as_ref();
        if let Some(motor) = looked_at.or(self.helps.returning.as_ref()) {
            let model = self.knowledge.model.as_ref()?;
            let moves = |&joint: &usize| motor_of(model, joint).is_some_and(|m| m.0 == *motor);
            let joint = (0..model.joints.len()).find(moves)?;
            return Some(Job::LookAtJoint { joint });
        }
        self.learning.as_ref().map(|_| Job::Learning)
    }
}
