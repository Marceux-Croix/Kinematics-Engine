//! The poses in which one spot of a link touched something, a mark or a surface.

use crate::{
    Fit, Observations,
    residuals::Motions,
    weak_axes::{is_hidden, lever},
};
use nalgebra::Isometry3;

/// The touches of one spot.
#[derive(Clone)]
pub(crate) struct Touches {
    pub link: usize,
    /// The movements of the joints: first the reference pose, then each touch. There are no
    /// tracks.
    poses: Observations,
    /// The number that each touch has in the evidence.
    numbers: Vec<usize>,
    /// How far the tip is from the axis that turns the link (`weak_axes`).
    lever: Option<f64>,
    /// Whether the touches cannot show this axis.
    hides: bool,
}

impl Touches {
    /// `reference` and `touches` hold positions of the motors.
    pub fn new(fit: &Fit, link: usize, reference: &[f64], touches: &[Vec<f64>]) -> Self {
        let motors = std::iter::once(reference.to_vec()).chain(touches.iter().cloned());
        let poses = Observations {
            motors: motors.collect(),
            ..Default::default()
        };
        let mut touches = Self {
            link,
            poses: fit.structure.as_joints(&poses),
            numbers: (0..touches.len()).collect(),
            lever: None,
            hides: false,
        };
        let motions = Motions::new(fit, &touches.poses);
        let poses = 1..touches.poses.motors.len();
        let tip_lever = lever(fit, link, |part| {
            poses.clone().map(|pose| motions.link(pose, part)).collect()
        });
        touches.lever = tip_lever;
        touches
    }

    /// Decides whether the touches can show the axis that turns their link. `miss` is how far
    /// they are from the answer of the pictures, in units of the fit.
    pub fn find_hidden(&mut self, miss: f64) {
        self.hides = self.lever.is_some_and(|lever| is_hidden(lever, miss));
    }

    /// Returns the joint whose axis direction must stay as the pictures have it.
    pub fn still(&self) -> Option<usize> {
        self.hides.then_some(self.link)
    }

    pub fn count(&self) -> usize {
        self.numbers.len()
    }

    /// Returns the numbers that the touches have in the evidence.
    pub fn numbers(&self) -> &[usize] {
        &self.numbers
    }

    /// Returns the touches without the one at place `at` in the present list.
    pub fn without(&self, at: usize) -> Self {
        let mut rest = self.clone();
        rest.poses.motors.remove(at + 1);
        rest.numbers.remove(at);
        rest
    }

    /// Returns whether the joints before the link stand differently in at least two touches.
    pub fn are_different(&self, fit: &Fit) -> bool {
        /// A smaller movement (radians) says nothing.
        const STILL: f64 = 0.01;
        let chain = fit.structure.chain(self.link);
        let (first, rest) = (&self.poses.motors[1], &self.poses.motors[2..]);
        rest.iter()
            .any(|pose| chain.iter().any(|&j| (pose[j] - first[j]).abs() > STILL))
    }

    /// Returns the motion of the link from the reference pose to each touch.
    pub fn links(&self, fit: &Fit) -> Vec<Isometry3<f64>> {
        let motions = Motions::new(fit, &self.poses);
        (1..self.poses.motors.len())
            .map(|pose| motions.link(pose, self.link))
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_arm::{JOINTS, arm};

    fn touches(turns: &[f64]) -> Touches {
        let poses: Vec<Vec<f64>> = turns.iter().map(|turn| vec![*turn; JOINTS]).collect();
        Touches::new(&arm(), 4, &[0.0; JOINTS], &poses)
    }

    #[test]
    fn touches_in_one_pose_are_not_different() {
        assert!(!touches(&[0.3, 0.3]).are_different(&arm()));
        assert!(touches(&[0.3, 0.3, 0.2]).are_different(&arm()));
    }

    #[test]
    fn the_remaining_touches_keep_their_numbers_and_poses() {
        let (all, rest) = (
            touches(&[0.1, 0.2, 0.3]),
            touches(&[0.1, 0.2, 0.3]).without(1),
        );
        assert_eq!(rest.numbers(), [0, 2]);
        assert_eq!(rest.without(0).numbers(), [2]);
        assert_eq!(rest.links(&arm())[1], all.links(&arm())[2]);
    }
}
