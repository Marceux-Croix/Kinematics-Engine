//! Tells which pose would teach the most. The answer comes from the present fit:
//! each candidate is added as if it had been seen, and the errors of the joint
//! axes are computed again.

use crate::{
    Fit, Observations,
    init::fine_options,
    residuals::{Motions, predicted},
    solver::covariance,
};

/// The candidate that shrinks the usual error of the joint axes the most, with
/// the share by which it does so. `candidates` are motor positions, and `noise` is
/// the usual tracking error in pixels.
pub fn best_next(
    fit: &Fit,
    seen: &Observations,
    noise: f64,
    candidates: &[Vec<f64>],
) -> Option<(usize, f64)> {
    let now = axis_error(fit, seen, noise);
    candidates
        .iter()
        .map(|candidate| 1.0 - axis_error(fit, &imagine(fit, seen, candidate), noise) / now)
        .enumerate()
        .max_by(|a, b| a.1.total_cmp(&b.1))
}

/// Usual error of all solved joint axes together, in radians.
fn axis_error(fit: &Fit, seen: &Observations, noise: f64) -> f64 {
    let covariance = covariance(fit, seen, &fine_options(noise));
    let solved = (0..fit.solved.len()).filter(|&motor| fit.solved[motor]);
    solved
        .map(|motor| fit.screw_start(motor))
        .map(|start| covariance[(start, start)] + covariance[(start + 1, start + 1)])
        .sum::<f64>()
        .max(0.0)
        .sqrt()
}

/// The same data with one more pose, in which every point of the fit is seen
/// exactly where the fit puts it.
fn imagine(fit: &Fit, seen: &Observations, motors: &[f64]) -> Observations {
    let mut seen = seen.clone();
    seen.motors.push(motors.to_vec());
    let motions = Motions::new(fit, &seen);
    let pose = seen.motors.len() - 1;
    for index in 0..seen.tracks.len() {
        let pixel = fit
            .uses(index)
            .then(|| predicted(fit, &seen, &motions, index, pose))
            .flatten();
        seen.tracks[index].pixels.push(pixel.map(|p| [p.x, p.y]));
    }
    seen
}
