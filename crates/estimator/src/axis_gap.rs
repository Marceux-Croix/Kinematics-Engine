//! Calculates the gap between the axes of two joints, as a person would measure it.

use crate::{Fit, yardstick::Yardstick};
use nalgebra::Vector3;

/// Axes with a smaller sine of the angle between them count as parallel. It is the same limit
/// (about 6 degrees) as for the length that sets the size of a finished model.
const PARALLEL: f64 = 0.1;

/// Two axes with the way to measure between them. The way is chosen once, at the start of a
/// calculation. If it could change on the way, the distance would jump and the solver could
/// not follow it.
#[derive(Clone)]
pub(crate) struct AxisPair {
    joints: [usize; 2],
    is_parallel: bool,
}

impl AxisPair {
    /// With `must_be_parallel` the axes count as parallel even when the fit has them farther
    /// apart.
    pub fn new(fit: &Fit, joints: [usize; 2], must_be_parallel: bool) -> Self {
        let [one, other] = joints.map(|joint| fit.screws[joint].direction);
        Self {
            joints,
            is_parallel: must_be_parallel || one.cross(&other).norm() < PARALLEL,
        }
    }

    pub fn joints(&self) -> [usize; 2] {
        self.joints
    }

    /// Returns the shift from one axis to the other at the reference pose. For parallel axes it
    /// is measured at the parts, square to the first axis. For others it is the shortest one
    /// between the two lines.
    pub fn gap(&self, fit: &Fit, yardstick: &Yardstick) -> Vector3<f64> {
        let [from, to] = self.joints.map(|joint| yardstick.anchor(fit, joint));
        let [one, other] = self
            .joints
            .map(|joint| fit.screws[joint].direction.into_inner());
        let between = to - from;
        let across = one.cross(&other).try_normalize(1e-9);
        match across.filter(|_| !self.is_parallel) {
            Some(across) => across * between.dot(&across),
            None => between - one * between.dot(&one),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_arm::arm;
    use nalgebra::{Point3, Unit};

    /// Joint 1 runs along x through the first place, and joint 2 along the given direction
    /// through a place 0.3 above it and 0.4 farther along x.
    fn gap(direction: Vector3<f64>, must_be_parallel: bool) -> f64 {
        let mut fit = arm();
        fit.screws[1].direction = Vector3::x_axis();
        fit.screws[1].through = Point3::new(0.0, 0.0, 1.0);
        fit.screws[2].direction = Unit::new_normalize(direction);
        fit.screws[2].through = Point3::new(0.4, 0.3, 1.0);
        // The points of both links are beside the second place.
        for point in fit.points[8..24].iter_mut().flatten() {
            *point = Point3::new(0.4, 0.3, 1.0);
        }
        let yardstick = Yardstick::new(&fit).unwrap();
        AxisPair::new(&fit, [1, 2], must_be_parallel)
            .gap(&fit, &yardstick)
            .norm()
    }

    #[test]
    fn parallel_axes_are_measured_square_to_them() {
        assert!((gap(Vector3::x(), false) - 0.3).abs() < 1e-9);
        assert!((gap(Vector3::new(1.0, 0.0, 0.05), false) - 0.3).abs() < 1e-3);
    }

    #[test]
    fn crossing_axes_are_measured_at_their_nearest_places() {
        assert!((gap(Vector3::z(), false) - 0.3).abs() < 1e-9);
        assert!(gap(Vector3::y(), false) < 1e-9);
        assert!((gap(Vector3::new(1.0, 0.2, 0.0), true) - 0.3).abs() < 1e-9);
    }
}
