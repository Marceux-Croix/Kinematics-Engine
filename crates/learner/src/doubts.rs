//! Tells which joints should move again, because the program does not trust their axes.

use estimator::Fit;

/// Most pairs of joints for one round, so that a round takes about a minute.
const MOST: usize = 3;

/// The joints in doubt, each with its neighbor that is the least certain. The least
/// certain joints come first.
pub(crate) fn doubted_pairs(fit: &Fit) -> Vec<(usize, usize)> {
    let doubted: Vec<usize> = (0..fit.solved.len())
        .filter(|&motor| fit.doubt(motor).is_some())
        .collect();
    pairs(&doubted, &fit.structure.parent, &fit.disagreement)
}

fn pairs(doubted: &[usize], parent: &[Option<usize>], unsure: &[f64]) -> Vec<(usize, usize)> {
    let mut order = doubted.to_vec();
    order.sort_by(|a, b| unsure[*b].total_cmp(&unsure[*a]));
    let mut pairs: Vec<(usize, usize)> = vec![];
    for motor in order {
        let carried = (0..parent.len()).filter(|&other| parent[other] == Some(motor));
        // A joint without a known neighbor goes with the one beside it on the wire.
        let beside = [motor.checked_sub(1), Some(motor + 1)];
        let beside = beside.into_iter().flatten().filter(|m| *m < parent.len());
        let near: Vec<usize> = parent[motor].into_iter().chain(carried).collect();
        let near = if near.is_empty() {
            beside.collect()
        } else {
            near
        };
        let other = near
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
