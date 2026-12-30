//! Tells which motors should move again, because the program does not trust the axes of
//! their joints.

use estimator::Fit;

/// Most pairs of joints for one round, so that a round takes about a minute.
const MOST: usize = 3;

/// Pairs of motors to move together: each motor in doubt with the neighbor that is the
/// least certain. The least certain come first. A motor that moved nothing so far is also
/// in doubt.
pub(crate) fn doubted_pairs(fit: &Fit) -> Vec<(usize, usize)> {
    let carriers = fit.structure.carriers_of_motors();
    let joints: Vec<Option<usize>> = (0..carriers.len())
        .map(|motor| fit.structure.joint_of(motor))
        .collect();
    let in_doubt = |joint: Option<usize>| joint.is_none_or(|joint| fit.needs_another_look(joint));
    let doubted: Vec<usize> = (0..joints.len())
        .filter(|&motor| in_doubt(joints[motor]))
        .collect();
    let unsure: Vec<f64> = joints
        .iter()
        .map(|joint| joint.map_or(0.0, |joint| fit.disagreement[joint]))
        .collect();
    pairs(&doubted, &carriers, &unsure)
}

/// The pairs for the motors in `doubted`. `parent` names the motor that carries each
/// motor, and `unsure` how much each is in doubt.
fn pairs(doubted: &[usize], parent: &[Option<usize>], unsure: &[f64]) -> Vec<(usize, usize)> {
    let mut order = doubted.to_vec();
    order.sort_by(|a, b| unsure[*b].total_cmp(&unsure[*a]));
    let mut pairs: Vec<(usize, usize)> = vec![];
    for motor in order {
        let other = neighbors(motor, parent)
            .into_iter()
            .max_by(|a, b| unsure[*a].total_cmp(&unsure[*b]));
        if let Some(other) = other
            && !pairs.contains(&(other, motor))
        {
            pairs.push((motor, other));
        }
    }
    pairs.truncate(MOST);
    pairs
}

/// The motor that carries this one, and then those that it carries. A joint without a known
/// neighbor goes with those beside it on the wire.
pub(crate) fn neighbors(motor: usize, parent: &[Option<usize>]) -> Vec<usize> {
    let carried = (0..parent.len()).filter(|&other| parent[other] == Some(motor));
    let near: Vec<usize> = parent[motor].into_iter().chain(carried).collect();
    if !near.is_empty() {
        return near;
    }
    let beside = [motor.checked_sub(1), Some(motor + 1)];
    let beside = beside.into_iter().flatten();
    beside.filter(|other| *other < parent.len()).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    const CHAIN: [Option<usize>; 4] = [None, Some(0), Some(1), Some(2)];

    #[test]
    fn no_doubt_needs_no_move() {
        assert_eq!(pairs(&[], &CHAIN, &[0.0; 4]), []);
    }

    #[test]
    fn the_least_certain_joint_comes_first_and_no_pair_comes_twice() {
        let unsure = [0.01, 0.02, 0.09, 0.05];
        assert_eq!(pairs(&[1, 2, 3], &CHAIN, &unsure), [(2, 3), (1, 2)]);
    }

    #[test]
    fn a_joint_on_its_own_goes_with_its_neighbor_on_the_wire() {
        assert_eq!(pairs(&[2], &[None; 3], &[0.0, 0.1, 0.2]), [(2, 1)]);
        assert_eq!(pairs(&[0], &[None], &[0.0]), []);
    }
}
