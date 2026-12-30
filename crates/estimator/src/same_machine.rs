//! Tells whether two answers are the same machine with its joints in another order.
//!
//! A search can find one machine twice with other numbers for its joints. Without this test,
//! the second one would count as another possible machine and put the answer in doubt.

use crate::Fit;

/// Returns whether the two answers have the same parts and connections. Each part of `one` must
/// have a partner in `other` that holds most of its points. Partners must have carriers that
/// are partners too, and either both have a motor or neither has one.
pub(crate) fn is_same_machine(one: &Fit, other: &Fit) -> bool {
    if one.screws.len() != other.screws.len() || one.pins.len() != other.pins.len() {
        return false;
    }
    let link =
        |fit: &Fit, track: usize| fit.structure.link_of_track[track].filter(|_| fit.uses(track));
    let partner = |joint: usize| -> Option<usize> {
        let own = (0..one.points.len()).filter(|&track| link(one, track) == Some(joint));
        let theirs: Vec<usize> = own.filter_map(|track| link(other, track)).collect();
        let count = |to: usize| theirs.iter().filter(|link| **link == to).count();
        let best = (0..other.screws.len()).max_by_key(|&to| count(to))?;
        (2 * count(best) > theirs.len()).then_some(best)
    };
    let partners: Option<Vec<usize>> = (0..one.screws.len()).map(partner).collect();
    let Some(partners) = partners else {
        return false;
    };
    let mut all = partners.clone();
    all.sort_unstable();
    all.dedup();
    all.len() == partners.len()
        && partners.iter().enumerate().all(|(joint, &same)| {
            let carrier = one.structure.parent[joint].map(|carrier| partners[carrier]);
            one.is_passive(joint) == other.is_passive(same)
                && carrier == other.structure.parent[same]
        })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Observations, Structure, init::blank_fit};
    use mechanism::JointKind;
    use nalgebra::Point3;

    /// Three joints on one motor. The parts hold the points as `links` says.
    fn machine(parent: [Option<usize>; 3], links: [usize; 6]) -> Fit {
        let structure = Structure {
            parent: parent.to_vec(),
            link_of_track: links.map(Some).to_vec(),
            kinds: vec![JointKind::Rotating; 3],
            drives: vec![vec![(0, 1.0)]; 3],
            notes: vec![None],
        };
        let seen = Observations {
            picture_sizes: vec![[1280.0, 720.0]],
            motors: vec![vec![0.0]],
            tracks: vec![],
        };
        let mut fit = blank_fit(&seen, &structure, 0.95, true, 0.3);
        fit.points = vec![Some(Point3::new(0.0, 0.0, 1.0)); 6];
        fit
    }

    #[test]
    fn another_order_of_the_joints_is_the_same_machine() {
        let one = machine([None, Some(0), None], [0, 0, 1, 1, 2, 2]);
        let turned = machine([None, None, Some(0)], [0, 0, 2, 2, 1, 1]);
        assert!(is_same_machine(&one, &turned));
    }

    #[test]
    fn another_carrier_or_other_parts_make_another_machine() {
        let one = machine([None, Some(0), None], [0, 0, 1, 1, 2, 2]);
        let beside = machine([None, None, None], [0, 0, 1, 1, 2, 2]);
        let mixed = machine([None, Some(0), None], [0, 0, 1, 1, 1, 1]);
        assert!(!is_same_machine(&one, &beside));
        assert!(!is_same_machine(&one, &mixed));
    }
}
