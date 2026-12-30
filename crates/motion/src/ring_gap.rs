//! Tells whether the closed rings of a machine still close at a position.
//!
//! When several motors move one ring, some combinations of their positions pull it apart. The
//! calculation of the passive joints then gives the nearest shape, with a gap at a pin. The real
//! machine cannot go there, so such a position is not allowed.

use mechanism::{Mechanism, link_poses, loop_errors, solve_passive};

/// Returns the largest gap at a pin when the motors are at `positions`, in the length unit of the
/// model. Zero for a machine without rings. Infinite when the pose cannot be calculated.
pub(crate) fn ring_gap(mechanism: &Mechanism, positions: &[f64]) -> f64 {
    if mechanism.loops.is_empty() {
        return 0.0;
    }
    let Ok(poses) = link_poses(mechanism, &solve_passive(mechanism, positions)) else {
        return f64::INFINITY;
    };
    let gaps = loop_errors(mechanism, &poses);
    let gaps = gaps.iter().map(|error| error.fixed_rows::<3>(0).norm());
    gaps.fold(0.0, f64::max)
}
