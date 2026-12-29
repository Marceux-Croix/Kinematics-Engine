//! Poses farther out than usual, for a machine that the usual poses do not explain.

use estimator::{Fit, Observations, most_telling};

/// Most motors for one round. Each one takes about half a minute.
const MOST: usize = 3;

/// Motor positions that turn each motor in doubt alone, as far as `widest` to each side. The
/// one on which the possible answers disagree the most comes first. Without an answer, all
/// motors are in doubt.
pub(crate) fn wide_turns(
    answer: Option<&Fit>,
    seen: &Observations,
    noise: f64,
    rest: &[f64],
    widest: f64,
) -> Vec<Vec<f64>> {
    let motors = match answer {
        Some(fit) => fit.motors_in_doubt(),
        None => (0..rest.len()).collect(),
    };
    let mut turns: Vec<Vec<f64>> = motors
        .into_iter()
        .take(MOST)
        .flat_map(|motor| [widest, -widest].map(|turn| (motor, turn)))
        .map(|(motor, turn)| {
            let mut pose = rest.to_vec();
            pose[motor] = seen.motors[0][motor] + turn;
            pose
        })
        .collect();
    if let Some(best) = answer.and_then(|fit| most_telling(fit, seen, noise, &turns)) {
        turns[..=best.index].rotate_right(1);
    }
    turns
}
