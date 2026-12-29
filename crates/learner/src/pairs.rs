//! Poses that turn a joint together with the next one.
//!
//! A smooth part that spins looks still. When its joint is held turned while the next
//! joint bends, the plane of the bend shows the axis of the spin.

use estimator::{Observations, find_structure};

/// Four poses for each pair: both joints turned by `reach`, in every mix of directions.
pub(crate) fn paired_poses(seen: &Observations, noise: f64, reach: f64) -> Vec<Vec<f64>> {
    let start = &seen.motors[0];
    let mut poses = vec![];
    for (carrier, carried) in pairs(&find_structure(seen, noise).carriers_of_motors()) {
        for (first, second) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
            let mut pose = start.clone();
            pose[carrier] += first * reach;
            pose[carried] += second * reach;
            poses.push(pose);
        }
    }
    poses
}

/// Each motor with the one that carries it. A motor whose carrier is not known, because
/// little was seen of its part, goes with its neighbors on the wire: most arms number
/// their motors along the arm.
fn pairs(parent: &[Option<usize>]) -> Vec<(usize, usize)> {
    let mut pairs: Vec<(usize, usize)> = vec![];
    let mut add = |a: usize, b: usize| {
        if !pairs.contains(&(a, b)) && !pairs.contains(&(b, a)) {
            pairs.push((a, b));
        }
    };
    for (motor, carrier) in parent.iter().enumerate() {
        match carrier {
            Some(carrier) => add(*carrier, motor),
            None => {
                if motor > 0 {
                    add(motor - 1, motor);
                }
                if motor + 1 < parent.len() {
                    add(motor, motor + 1);
                }
            }
        }
    }
    pairs
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_chain_gives_each_pair_once() {
        let chain = [None, Some(0), Some(1), Some(2)];
        assert_eq!(pairs(&chain), [(0, 1), (1, 2), (2, 3)]);
    }

    #[test]
    fn a_motor_that_nothing_seems_to_carry_is_paired_with_its_neighbors() {
        let unclear = [None, Some(0), None, Some(1)];
        assert_eq!(pairs(&unclear), [(0, 1), (1, 2), (2, 3), (1, 3)]);
    }

    #[test]
    fn one_motor_has_no_pair() {
        assert_eq!(pairs(&[None]), []);
    }
}
