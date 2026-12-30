//! Places the draft at the present motor positions.

use super::*;
use crate::overlay::draft_skeletons;
use protocol::DraftPose;

impl Arm {
    /// The draft at the present motor positions, with its links as lines for each camera.
    /// `None` without a draft.
    pub(super) fn draft_pose(&self, motors: &[MotorState]) -> Option<DraftPose> {
        let model = self.drafts.shown()?;
        let position = |address: &MotorAddress| {
            let mut all = motors.iter();
            all.find(|motor| motor.id.0 == address.0)?.position
        };
        let joints = with_passive(model, joints_at(model, position));
        let present: Option<Vec<f64>> = joints.iter().copied().collect();
        let lines = present.map(|present| draft_skeletons(model, &present, &self.views));
        Some(DraftPose {
            joints,
            skeletons: lines.unwrap_or_default(),
        })
    }
}
