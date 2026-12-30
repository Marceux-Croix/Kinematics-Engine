//! Measures lengths of a fit as shares of the machine, while the solver changes the fit.
//!
//! Pictures do not show the size of a machine, so the whole fit may grow or shrink in a
//! calculation without any effect. A fact such as "these axes meet within 0.5% of the size"
//! must not be easier to satisfy after the fit shrank. The followed points give the size once,
//! at the start. After that the size follows the distances of the axes from the first camera,
//! because these are among the shared unknowns of the solver and grow with the fit.

use crate::{
    Fit,
    result::anchor,
    wild_points::{used_points, usual_size},
};
use nalgebra::Point3;

/// The size of the machine and the middle of each joint at the start of a calculation.
#[derive(Clone)]
pub(crate) struct Yardstick {
    /// The joints with an axis that has a place.
    turning: Vec<usize>,
    /// The usual distance of these axes from the first camera at the start.
    distance: f64,
    size: f64,
    /// For each joint the place on its axis that is nearest the points of its link.
    anchors: Vec<Point3<f64>>,
}

impl Yardstick {
    /// Returns `None` when no joint turns or when there are no points.
    pub fn new(fit: &Fit) -> Option<Self> {
        let joints = 0..fit.screws.len();
        let turning = joints
            .clone()
            .filter(|&joint| fit.solved[joint] && !fit.screws[joint].slides());
        let mut yardstick = Self {
            turning: turning.collect(),
            distance: 1.0,
            size: usual_size(&used_points(fit))?,
            anchors: joints.map(|joint| anchor(fit, joint)).collect(),
        };
        yardstick.distance = yardstick.growth(fit);
        (yardstick.distance > 0.0 && yardstick.size > 0.0).then_some(yardstick)
    }

    /// Returns how many times as large as at the start the fit is now.
    fn growth(&self, fit: &Fit) -> f64 {
        let squared = self.turning.iter().map(|&joint| {
            let axis = &fit.screws[joint];
            axis.nearest_to(&Point3::origin())
                .through
                .coords
                .norm_squared()
        });
        (squared.sum::<f64>() / self.turning.len().max(1) as f64).sqrt() / self.distance
    }

    /// Returns the size of the machine in the present unit of length of the fit.
    pub fn size(&self, fit: &Fit) -> f64 {
        self.size * self.growth(fit)
    }

    /// Returns the place on the present axis of a joint that is nearest the points of its link.
    pub fn anchor(&self, fit: &Fit, joint: usize) -> Point3<f64> {
        let place = self.anchors[joint] * self.growth(fit);
        fit.screws[joint].nearest_to(&place).through
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_arm::arm;

    #[test]
    fn the_size_grows_with_the_fit() {
        let mut fit = arm();
        let yardstick = Yardstick::new(&fit).unwrap();
        let (size, place) = (yardstick.size(&fit), yardstick.anchor(&fit, 1));
        fit.rescale(3.0);
        assert!((yardstick.size(&fit) - 3.0 * size).abs() < 1e-9);
        assert!((yardstick.anchor(&fit, 1) - place * 3.0).norm() < 1e-9);
    }

    #[test]
    fn a_machine_without_a_turning_joint_has_no_yardstick() {
        let mut fit = arm();
        for screw in &mut fit.screws {
            screw.kind = mechanism::JointKind::Sliding;
        }
        assert!(Yardstick::new(&fit).is_none());
    }
}
