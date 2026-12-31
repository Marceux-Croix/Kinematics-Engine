//! Keeps every pose inside the known ends of the joints.

use crate::explore::Explorer;
use estimator::{Fit, Observations};

/// A motor stays this far from a known end, in radians.
const ROOM: f64 = 0.03;

/// An explorer whose poses are cut to what the motors can reach.
pub(crate) struct Within<'a> {
    explorer: &'a mut dyn Explorer,
    ranges: Vec<[f64; 2]>,
}

impl<'a> Within<'a> {
    /// `ranges` are the lowest and the highest position of each motor, infinite where no end is
    /// known. `start` is always allowed. The arm reaches each pose from `take_up` below it, so
    /// this much more room is kept at the low end.
    pub fn new(
        explorer: &'a mut dyn Explorer,
        ranges: &[[f64; 2]],
        start: &[f64],
        take_up: f64,
    ) -> Self {
        let allowed = |(&[low, high], &at): (&[f64; 2], &f64)| {
            [(low + ROOM + take_up).min(at), (high - ROOM).max(at)]
        };
        Self {
            explorer,
            ranges: ranges.iter().zip(start).map(allowed).collect(),
        }
    }

    /// Cuts each position of a pose to the range of its motor.
    pub fn cut(&self, mut pose: Vec<f64>) -> Vec<f64> {
        for (position, [low, high]) in pose.iter_mut().zip(&self.ranges) {
            *position = position.clamp(*low, *high);
        }
        pose
    }
}

impl Within<'_> {
    /// Cuts the turn of one motor away from `start`.
    pub fn cut_turn(&self, motor: usize, start: f64, turn: f64) -> f64 {
        let [low, high] = self.ranges[motor];
        (start + turn).clamp(low, high) - start
    }
}

impl Explorer for Within<'_> {
    fn next(&mut self, seen: &Observations, reach: f64) -> Option<Vec<f64>> {
        let pose = self.explorer.next(seen, reach)?;
        Some(self.cut(pose))
    }

    fn farther(&mut self, seen: &Observations, widest: f64) -> Option<Vec<f64>> {
        let pose = self.explorer.farther(seen, widest)?;
        Some(self.cut(pose))
    }

    fn planned(&mut self) -> Option<Vec<f64>> {
        let pose = self.explorer.planned()?;
        Some(self.cut(pose))
    }

    fn answer(&mut self) -> Option<Fit> {
        self.explorer.answer()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Far;

    impl Explorer for Far {
        fn next(&mut self, _: &Observations, reach: f64) -> Option<Vec<f64>> {
            Some(vec![reach, -reach, reach])
        }
        fn farther(&mut self, _: &Observations, widest: f64) -> Option<Vec<f64>> {
            Some(vec![-widest, widest, -widest])
        }
    }

    #[test]
    fn no_pose_goes_past_a_known_end() {
        let seen = Observations {
            picture_sizes: vec![],
            motors: vec![],
            tracks: vec![],
        };
        let free = [f64::NEG_INFINITY, f64::INFINITY];
        let mut far = Far;
        let ranges = [[-0.2, 0.3], free, [0.0, 0.5]];
        let mut within = Within::new(&mut far, &ranges, &[0.0, 0.0, 0.01], 0.05);
        let near = |pose: Option<Vec<f64>>, expected: [f64; 3]| {
            let pairs = pose.unwrap().into_iter().zip(expected);
            pairs.for_each(|(a, b)| assert!((a - b).abs() < 1e-9, "{a} is not {b}"));
        };
        near(within.next(&seen, 1.0), [0.27, -1.0, 0.47]);
        // The third motor starts nearer to its end than the room, and may stay there.
        near(within.farther(&seen, 1.0), [-0.12, 1.0, 0.01]);
    }
}
