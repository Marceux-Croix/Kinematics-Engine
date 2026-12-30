//! Poses that turn a joint together with the next one.
//!
//! A smooth part that spins looks still. When its joint is held turned while the next
//! joint bends, the plane of the bend shows the axis of the spin.
//!
//! Branches that nothing connects do not move the points of each other. So each branch can
//! turn a pair of its own in the same pose, which saves most of the time on a machine with
//! many branches.

use estimator::{Observations, find_structure};

/// Two motors: the carrier and the one that it carries.
type Pair = (usize, usize);

/// Four poses for each group of pairs: both joints of a pair turned by `reach`, in every mix
/// of directions.
pub(crate) fn paired_poses(seen: &Observations, noise: f64, reach: f64) -> Vec<Vec<f64>> {
    let start = &seen.motors[0];
    let parent = find_structure(seen, noise).carriers_of_motors();
    let mut poses = vec![];
    for group in side_by_side(&pairs(&parent), &parent) {
        for (first, second) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
            let mut pose = start.clone();
            for (carrier, carried) in &group {
                pose[*carrier] += first * reach;
                pose[*carried] += second * reach;
            }
            poses.push(pose);
        }
    }
    poses
}

/// Puts pairs on different branches into one group. The pairs of one branch stay apart.
fn side_by_side(pairs: &[Pair], parent: &[Option<usize>]) -> Vec<Vec<Pair>> {
    let base = |motor: usize| {
        // No way to the base is longer than the number of motors.
        (0..parent.len()).fold(motor, |at, _| parent[at].unwrap_or(at))
    };
    let branches = |(one, other): Pair| [base(one), base(other)];
    let mut groups: Vec<Vec<Pair>> = vec![];
    for &pair in pairs {
        let own = branches(pair);
        let is_free = |group: &&mut Vec<Pair>| {
            let mut taken = group.iter().flat_map(|&other| branches(other));
            taken.all(|branch| !own.contains(&branch))
        };
        match groups.iter_mut().find(is_free) {
            Some(group) => group.push(pair),
            None => groups.push(vec![pair]),
        }
    }
    groups
}

/// Each motor with the one that carries it. A motor whose carrier is not known, because
/// little was seen of its part, goes with its neighbors on the wire: most arms number
/// their motors along the arm.
fn pairs(parent: &[Option<usize>]) -> Vec<Pair> {
    let mut pairs: Vec<Pair> = vec![];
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
    fn the_pairs_of_a_chain_stay_apart() {
        let chain = [None, Some(0), Some(1), Some(2)];
        let groups = side_by_side(&pairs(&chain), &chain);
        assert_eq!(groups, [[(0, 1)], [(1, 2)], [(2, 3)]]);
    }

    #[test]
    fn branches_turn_their_pairs_at_the_same_time() {
        let fork = [None, Some(0), Some(1), None, Some(3), Some(4)];
        let groups = side_by_side(&pairs(&fork), &fork);
        // The pair of the neighbors 2 and 3 on the wire is on both branches.
        assert_eq!(
            groups,
            [vec![(0, 1), (3, 4)], vec![(1, 2), (4, 5)], vec![(2, 3)]]
        );
    }

    #[test]
    fn one_motor_has_no_pair() {
        assert_eq!(pairs(&[None]), []);
    }
}
