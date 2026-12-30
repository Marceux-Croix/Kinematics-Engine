//! Collects what the moves of single motors clearly say about which joint carries which.
//!
//! A joint that carries another one moves all points that the other one moves. The search for
//! the best order of the joints (`order`) uses these pairs, so that it does not accept an order
//! that only fits the pictures by chance.

use crate::{Observations, Structure, structure::responses_to};

/// Fewer points than this can all have slipped.
const FEWEST: usize = 8;
/// More than this many times as many points must speak for a pair as against it.
const CLEARLY: usize = 4;

/// The pairs of joints that must lie on one chain, so that one carries the other.
pub(crate) struct Evidence {
    pairs: Vec<Pair>,
}

/// Two joints of which one carries the other.
struct Pair {
    /// The joint nearer the base.
    above: usize,
    /// The joint that it carries.
    below: usize,
    /// Whether both move the same points. The moves then do not tell which one carries the
    /// other.
    either: bool,
}

impl Evidence {
    /// Collects the pairs from the points that each motor moves. `single` has poses in which
    /// each motor moves alone, and `noise` is the usual tracking error in pixels.
    pub fn new(single: &Observations, noise: f64) -> Self {
        let motors = 0..single.motor_count();
        let moved: Vec<_> = motors
            .clone()
            .map(|m| responses_to(single, m, noise))
            .collect();
        Self::from_moves(&moved, |a, b| single.are_copies(a, b))
    }

    /// Collects the pairs from a table: `moved[motor][point]` tells whether the motor moves the
    /// point. Joints with the same motor say nothing about each other.
    fn from_moves(moved: &[Vec<Option<bool>>], same_motor: impl Fn(usize, usize) -> bool) -> Self {
        // Whether nearly all points that `below` moves are also moved by `above`.
        let carries = |above: usize, below: usize| {
            let count = |also: bool| {
                let both = moved[above].iter().zip(&moved[below]);
                let both = both.filter(|(a, b)| **a == Some(also) && **b == Some(true));
                both.count()
            };
            count(true) >= FEWEST && count(true) > CLEARLY * count(false)
        };
        let all = 0..moved.len();
        let pairs = all
            .clone()
            .flat_map(|above| all.clone().map(move |below| (above, below)))
            .filter(|&(above, below)| above != below && !same_motor(above, below))
            .filter(|&(above, below)| carries(above, below))
            .map(|(above, below)| Pair {
                above,
                below,
                either: carries(below, above),
            });
        Self {
            pairs: pairs.collect(),
        }
    }

    /// Returns how many pairs an order of the joints contradicts. `parent` holds the carrier of
    /// each joint.
    pub fn against(&self, parent: &[Option<usize>]) -> usize {
        let tree = Structure {
            parent: parent.to_vec(),
            link_of_track: vec![],
            kinds: vec![],
            drives: vec![],
            notes: vec![],
        };
        let carried = |above: usize, below: usize| tree.chain(below).contains(&above);
        let broken = self.pairs.iter().filter(|pair| {
            !(carried(pair.above, pair.below) || pair.either && carried(pair.below, pair.above))
        });
        broken.count()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Ten points on each of three links. The third motor spins its link, so it moves
    /// only some of the points clearly.
    fn evidence() -> Evidence {
        let moves = |from: usize, to: usize| -> Vec<Option<bool>> {
            (0..30)
                .map(|point| Some((from..to).contains(&point)))
                .collect()
        };
        Evidence::from_moves(&[moves(0, 30), moves(10, 30), moves(20, 30)], |_, _| false)
    }

    #[test]
    fn a_joint_that_all_others_carry_cannot_stand_on_the_base() {
        let evidence = evidence();
        assert_eq!(evidence.against(&[None, Some(0), Some(1)]), 0);
        assert_eq!(evidence.against(&[None, Some(0), None]), 2);
    }

    #[test]
    fn motors_that_move_the_same_points_may_come_in_either_order() {
        let same = vec![Some(true); 12];
        let evidence = Evidence::from_moves(&[same.clone(), same], |_, _| false);
        assert_eq!(evidence.against(&[None, Some(0)]), 0);
        assert_eq!(evidence.against(&[Some(1), None]), 0);
        assert_eq!(evidence.against(&[None, None]), 2);
    }

    #[test]
    fn two_joints_of_one_motor_may_sit_side_by_side() {
        let same = vec![Some(true); 12];
        let evidence = Evidence::from_moves(&[same.clone(), same], |_, _| true);
        assert_eq!(evidence.against(&[None, None]), 0);
    }

    #[test]
    fn few_points_say_nothing() {
        let few = vec![Some(true); FEWEST - 1];
        let evidence = Evidence::from_moves(&[few.clone(), few], |_, _| false);
        assert_eq!(evidence.against(&[None, None]), 0);
    }
}
