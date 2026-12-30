//! Tells which axes the measured facts really hold.
//!
//! A joint that was in doubt may count as known only when the facts say much about its own axis.
//! The direction of an axis has two unknowns. The facts must take away at least half of the
//! uncertainty (variance) in the direction in which the axis is least certain.

use crate::{
    Fit, Observations,
    facts::{Facts, Pulls},
    init::fine_options,
    solver::{Options, covariance},
};
use nalgebra::{DMatrix, Matrix2};

/// The largest share of the uncertainty that may be left.
const LEFT: f64 = 0.5;

/// Returns for each joint whether the facts hold its axis. `facts` has the pulls that the solver
/// used. Each axis is judged with its connections to all other
/// unknowns, so a fact about one joint can also hold the axis of another one.
pub(crate) fn held_axes(fit: &Fit, seen: &Observations, facts: &Facts) -> Vec<bool> {
    let with = |facts: &Facts| {
        let options = Options {
            facts: Some(facts),
            ..fine_options(fit.noise)
        };
        covariance(fit, seen, &options)
    };
    let (alone, helped) = (with(&facts.with_pulls(Pulls::all(0.0))), with(facts));
    let still = facts.still();
    let is_held = |joint: usize| {
        let start = fit.screw_start(joint);
        fit.solved[joint] && !still.contains(&joint) && is_much_smaller(&alone, &helped, start)
    };
    (0..fit.screws.len()).map(is_held).collect()
}

/// Compares the variance of the direction that starts at the unknown `start`, along the line in
/// which it is largest without the facts.
fn is_much_smaller(alone: &DMatrix<f64>, helped: &DMatrix<f64>, start: usize) -> bool {
    let direction = |covariance: &DMatrix<f64>| -> Matrix2<f64> {
        covariance.fixed_view::<2, 2>(start, start).into_owned()
    };
    let eigen = direction(alone).symmetric_eigen();
    let worst = eigen.eigenvalues.imax();
    let line = eigen.eigenvectors.column(worst).into_owned();
    let left = (line.transpose() * direction(helped) * line)[0];
    left <= LEFT * eigen.eigenvalues[worst]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_the_least_certain_direction_counts() {
        let of = |a: f64, b: f64| DMatrix::from_diagonal(&nalgebra::DVector::from_vec(vec![a, b]));
        let alone = of(1.0, 9.0);
        assert!(is_much_smaller(&alone, &of(1.0, 1.0), 0));
        assert!(!is_much_smaller(&alone, &of(0.1, 8.0), 0));
        assert!(!is_much_smaller(&alone, &alone, 0));
    }
}
