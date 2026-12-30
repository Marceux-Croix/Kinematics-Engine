//! Chooses where the other motors stand while one joint is looked at.
//!
//! What goes in: the present answer and the motor of the joint. What comes out: poses in which
//! this joint is turned and the camera sees its part from a new side. Random places of the other
//! motors are compared, and the one that shows the axis of the joint the best is taken.

use estimator::{Fit, Observations, best_for_motor};
use rand::{RngExt, rngs::StdRng};

/// Turns of a joint and its neighbor when they move together, as a share of the reach.
const SMALLER: f64 = 0.7;
/// Random places of the other joints that are compared.
pub(crate) const PLACES: usize = 12;

/// A pose in which each motor is at most `reach` from `start`.
pub(crate) fn random_pose(rng: &mut StdRng, start: &[f64], reach: f64) -> Vec<f64> {
    start
        .iter()
        .map(|at| at + rng.random_range(-reach..reach))
        .collect()
}

/// The pose that shows the joint of `motor` the best, or the first one when no answer can tell.
/// There must be at least one pose.
pub(crate) fn best_placed(
    answer: Option<&Fit>,
    seen: &Observations,
    noise: f64,
    motor: usize,
    mut poses: Vec<Vec<f64>>,
) -> Vec<f64> {
    let best = answer.and_then(|fit| best_for_motor(fit, seen, noise, motor, &poses));
    poses.swap_remove(best.unwrap_or(0))
}

/// Four poses that turn the two motors of a pair together, in every mix of directions. The
/// first motor of the pair is the one that must be seen well.
pub(crate) fn turned_pairs(
    answer: Option<&Fit>,
    seen: &Observations,
    noise: f64,
    (one, other): (usize, usize),
    reach: f64,
    rng: &mut StdRng,
) -> Vec<Vec<f64>> {
    let start = &seen.motors[0];
    let mixes = [[1.0, 1.0], [1.0, -1.0], [-1.0, 1.0], [-1.0, -1.0]];
    let turned = |[first, second]: [f64; 2]| {
        // The other joints stand elsewhere, so each part is seen from a new side.
        let place = |_| {
            let mut pose = random_pose(rng, start, reach);
            pose[one] = start[one] + first * SMALLER * reach;
            pose[other] = start[other] + second * SMALLER * reach;
            pose
        };
        let poses = (0..PLACES).map(place).collect();
        best_placed(answer, seen, noise, one, poses)
    };
    mixes.map(turned).into()
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand::SeedableRng;

    #[test]
    fn a_pair_turns_every_way_and_the_others_stand_elsewhere() {
        let seen = Observations {
            motors: vec![vec![1.0, 0.0, -1.0]],
            ..Observations::default()
        };
        let mut rng = StdRng::seed_from_u64(1);
        let poses = turned_pairs(None, &seen, 0.4, (2, 0), 0.5, &mut rng);
        let ways: Vec<_> = poses
            .iter()
            .map(|pose| [pose[2] + 1.0, pose[0] - 1.0].map(f64::signum))
            .collect();
        assert_eq!(ways, [[1.0, 1.0], [1.0, -1.0], [-1.0, 1.0], [-1.0, -1.0]]);
        for pose in &poses {
            assert!((pose[2] + 1.0).abs() - 0.35 < 1e-9);
            assert!(pose[1] != 0.0 && pose[1].abs() < 0.5);
        }
    }

    #[test]
    fn without_an_answer_the_first_place_is_taken() {
        let poses = vec![vec![1.0], vec![2.0]];
        let best = best_placed(None, &Observations::default(), 0.4, 0, poses);
        assert_eq!(best, [1.0]);
    }
}
