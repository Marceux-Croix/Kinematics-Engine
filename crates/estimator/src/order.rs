//! Corrects the order of the joints with poses in which several joints moved.
//!
//! Moving one joint at a time gives each axis but not always the order, because
//! a joint that spins its own link hardly moves the points on it. When several
//! joints move together, only the right order predicts the pictures.

use crate::{
    Fit, Observations, Structure, evidence::Evidence, residuals::Motions, solver::track_cost,
};

/// A new order must lower the error by at least this fraction.
const CLEARLY_BETTER: f64 = 0.01;

/// Tries changes of the order, one at a time, while they clearly help. A change may not
/// contradict more of what the moves of single motors showed than the order before. Joint
/// axes and points stay as they are. `single` has poses in which each motor moves alone.
/// Returns the total error.
pub(crate) fn improve_order(
    fit: &mut Fit,
    seen: &Observations,
    single: &Observations,
    noise: f64,
) -> f64 {
    let limit = 4.0 * noise;
    let mut cost = assign_links(fit, seen, limit);
    let evidence = Evidence::new(single, noise);
    loop {
        let against = evidence.against(&fit.structure.parent);
        let best = changes(&fit.structure.parent)
            .into_iter()
            .filter(|parent| evidence.against(parent) <= against)
            .map(|parent| {
                let mut trial = fit.clone();
                trial.structure.parent = parent;
                (assign_links(&mut trial, seen, limit), trial)
            })
            .min_by(|a, b| a.0.total_cmp(&b.0));
        match best {
            Some((lower, better)) if lower < cost * (1.0 - CLEARLY_BETTER) => {
                (cost, *fit) = (lower, better);
            }
            _ => return cost,
        }
    }
}

/// Puts each point on the link that explains it best. Returns the total error.
fn assign_links(fit: &mut Fit, seen: &Observations, limit: f64) -> f64 {
    let motors = fit.solved.len();
    let motions = Motions::new(fit, seen);
    let mut total = 0.0;
    for track in 0..seen.tracks.len() {
        let Some(before) = fit.structure.link_of_track[track] else {
            continue;
        };
        if fit.points[track].is_none() {
            continue;
        }
        // A point that no link can use costs more than any point that is used,
        // so an order never wins by hiding points.
        let sightings = seen.tracks[track].pixels.iter().flatten().count();
        let mut best = (1e4 * limit * limit * sightings as f64, before);
        for link in 0..motors {
            fit.structure.link_of_track[track] = Some(link);
            if fit.uses(track) {
                let cost = track_cost(fit, seen, &motions, track, limit);
                if cost < best.0 {
                    best = (cost, link);
                }
            }
        }
        fit.structure.link_of_track[track] = Some(best.1);
        total += best.0;
    }
    total
}

/// Every tree that differs by one simple change: a joint moves to another
/// carrier, goes in between a carrier and one of its joints, or changes places
/// with its carrier.
fn changes(parent: &[Option<usize>]) -> Vec<Vec<Option<usize>>> {
    let tree = Structure {
        parent: parent.to_vec(),
        link_of_track: vec![],
        kinds: vec![],
        drives: vec![],
        notes: vec![],
    };
    let motors = parent.len();
    let mut found = vec![];
    for motor in 0..motors {
        let carriers = (0..motors).filter(|&other| !tree.chain(other).contains(&motor));
        for carrier in carriers.map(Some).chain([None]) {
            let mut moved = parent.to_vec();
            moved[motor] = carrier;
            for next in (0..motors).filter(|&n| n != motor && parent[n] == carrier) {
                let mut between = moved.clone();
                between[next] = Some(motor);
                found.push(between);
            }
            if moved != parent {
                found.push(moved);
            }
        }
        if let Some(carrier) = parent[motor] {
            let mut swapped = parent.to_vec();
            for above in &mut swapped {
                *above = match *above {
                    Some(m) if m == motor => Some(carrier),
                    Some(m) if m == carrier => Some(motor),
                    other => other,
                };
            }
            swapped[motor] = parent[carrier];
            swapped[carrier] = Some(motor);
            found.push(swapped);
        }
    }
    found
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn no_change_makes_a_cycle() {
        for parent in changes(&[None, Some(0), Some(1), Some(1), Some(3)]) {
            for start in 0..parent.len() {
                let mut at = Some(start);
                for _ in 0..=parent.len() {
                    at = at.and_then(|motor| parent[motor]);
                }
                assert_eq!(at, None, "cycle in {parent:?}");
            }
        }
    }

    #[test]
    fn a_wrong_branch_can_become_a_chain() {
        let chain = vec![None, Some(0), Some(1), Some(2)];
        assert!(changes(&[None, Some(0), Some(1), Some(1)]).contains(&chain));
        assert!(changes(&[None, Some(0), Some(3), Some(1)]).contains(&chain));
    }
}
