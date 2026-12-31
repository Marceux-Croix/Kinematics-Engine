//! Corrects which joint carries which, with poses in which several joints moved.
//!
//! What goes in: a fit with known axes and all observations. What comes out: the same fit with
//! the order of the joints that predicts the pictures best, and each point on its best link.
//! The moves of single joints show each axis but not always the order, because a joint that
//! spins its own link hardly moves the points on it. When several joints move together, only
//! the right order predicts the pictures. The search changes the order in one place at a time,
//! as long as this clearly lowers the error.

use crate::{
    Fit, Observations, Structure,
    evidence::Evidence,
    parallel::shared_out,
    residuals::{Motions, predicted_on},
    solver::{PENALTY_BEHIND, huber},
};

/// A new order must lower the error by at least this share.
const CLEARLY_BETTER: f64 = 0.01;

/// Tries changes of the order, one at a time, while they clearly help. Then puts each point on
/// the link that explains it best. Returns the total error. A change may not contradict more of
/// what the moves of single motors showed (`Evidence`) than the present order does. The axes
/// and the places of the points do not change. `single` has poses in which each motor moves
/// alone.
pub(crate) fn improve_order(
    fit: &mut Fit,
    seen: &Observations,
    single: &Observations,
    noise: f64,
) -> f64 {
    let evidence = Evidence::new(single, noise);
    let mut now = Placement::new(fit, seen, 4.0 * noise);
    loop {
        let parent = &fit.structure.parent;
        let against = evidence.against(parent);
        let mut trials = changes(parent);
        trials.retain(|parent| evidence.against(parent) <= against);
        let limit = now.total * (1.0 - CLEARLY_BETTER);
        let costs = shared_out(&trials, |parent| now.cost_with(fit, seen, parent, limit));
        let best = trials.into_iter().zip(costs);
        let best = best.min_by(|a, b| a.1.total_cmp(&b.1));
        let Some((better, _)) = best.filter(|(_, cost)| *cost < limit) else {
            now.put_points(fit);
            return now.total;
        };
        now.put_points(fit);
        fit.structure.parent = better;
        now = Placement::new(fit, seen, 4.0 * noise);
    }
}

/// How well each point fits on each link, for one order of the joints.
///
/// A change of the order moves only the links whose chain to the base changes. The errors on
/// all other links stay the same, which saves most of the work on a machine with branches.
struct Placement {
    /// All points that have a link and a place.
    tracks: Vec<Place>,
    /// For each link, the joints from the base to it.
    chains: Vec<Vec<usize>>,
    /// Sum of the lowest errors of all points.
    total: f64,
    /// Pixel errors above this pull with constant force.
    robust: f64,
}

/// The errors of one point.
struct Place {
    track: usize,
    /// The error on each link. Infinite where a joint of the chain is not solved.
    costs: Vec<f64>,
    /// The error that counts when no link can be used. It is higher than that of any usual
    /// point, so an order never wins because it hides points.
    most: f64,
}

impl Place {
    /// Returns the error on the best link, at most `most`.
    fn lowest(&self) -> f64 {
        self.costs.iter().copied().fold(self.most, f64::min)
    }
}

impl Placement {
    /// Calculates the error of every point on every link, for the order that `fit` has.
    fn new(fit: &Fit, seen: &Observations, robust: f64) -> Self {
        let motions = Motions::new(fit, seen);
        let links: Vec<usize> = (0..fit.solved.len()).collect();
        let placed: Vec<usize> = (0..seen.tracks.len())
            .filter(|&t| fit.structure.link_of_track[t].is_some() && fit.points[t].is_some())
            .collect();
        let tracks = shared_out(&placed, |&track| {
            let sightings = seen.tracks[track].pixels.iter().flatten().count();
            let cost = |link: &usize| match is_usable(fit, &fit.structure, *link) {
                true => cost_on(fit, seen, &motions, [track, *link], robust, f64::INFINITY),
                false => f64::INFINITY,
            };
            Place {
                track,
                costs: links.iter().map(cost).collect(),
                most: 1e4 * robust * robust * sightings as f64,
            }
        });
        Self {
            total: tracks.iter().map(Place::lowest).sum(),
            chains: links.iter().map(|&l| fit.structure.chain(l)).collect(),
            tracks,
            robust,
        }
    }

    /// Returns the total error with another order (`parent`), or infinity as soon as it reaches
    /// `limit`.
    fn cost_with(
        &self,
        fit: &Fit,
        seen: &Observations,
        parent: &[Option<usize>],
        limit: f64,
    ) -> f64 {
        let mut trial = Fit {
            covariance: None,
            others: vec![],
            ..fit.clone()
        };
        trial.structure.parent = parent.to_vec();
        let motions = Motions::new(&trial, seen);
        // With closed rings, the position of every link can depend on the order of the others.
        let has_moved = |link: &usize| {
            !fit.pins.is_empty() || trial.structure.chain(*link) != self.chains[*link]
        };
        let (moved, same): (Vec<usize>, Vec<usize>) =
            (0..self.chains.len()).partition(|link| has_moved(link));
        let mut total = 0.0;
        for place in &self.tracks {
            let kept = same.iter().map(|&link| place.costs[link]);
            let mut lowest = kept.fold(place.most, f64::min);
            for &link in moved
                .iter()
                .filter(|&&l| is_usable(fit, &trial.structure, l))
            {
                let on = [place.track, link];
                lowest = lowest.min(cost_on(&trial, seen, &motions, on, self.robust, lowest));
            }
            total += lowest;
            if total >= limit {
                return f64::INFINITY;
            }
        }
        total
    }

    /// Puts each point on the link that explains it best. A point that no link explains stays
    /// where it is.
    fn put_points(&self, fit: &mut Fit) {
        for place in &self.tracks {
            let lowest = place.lowest();
            if let Some(link) = place.costs.iter().position(|cost| *cost == lowest) {
                fit.structure.link_of_track[place.track] = Some(link);
            }
        }
    }
}

/// Returns whether every joint between the base and the link is solved, itself included.
fn is_usable(fit: &Fit, structure: &Structure, link: usize) -> bool {
    structure.chain(link).iter().all(|&joint| fit.solved[joint])
}

/// Returns the error of a track on a link, or infinity as soon as it is over `most`.
fn cost_on(
    fit: &Fit,
    seen: &Observations,
    motions: &Motions,
    [track, link]: [usize; 2],
    robust: f64,
    most: f64,
) -> f64 {
    let own = &seen.tracks[track];
    let mut total = 0.0;
    for (pose, pixel) in own.pixels.iter().enumerate() {
        let Some([x, y]) = *pixel else { continue };
        total += match predicted_on(fit, seen, motions, track, pose, link) {
            Some(there) => huber((there.x - x).hypot(there.y - y) / own.blur_at(pose), robust),
            None => PENALTY_BEHIND,
        };
        if total > most {
            return f64::INFINITY;
        }
    }
    total
}

/// Returns every order that differs by one simple change: a joint moves to another carrier,
/// goes in between a carrier and one of its joints, or changes places with its carrier.
/// `parent` holds the carrier of each joint.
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
        found.extend(swapped(parent, motor));
    }
    found
}

/// Returns the order in which a joint and its carrier have changed places. What they carried
/// stays at its place: all joints beyond both are still beyond both. `None` for a joint on the
/// base.
pub(crate) fn swapped(parent: &[Option<usize>], motor: usize) -> Option<Vec<Option<usize>>> {
    let carrier = parent[motor]?;
    let change = |above: &Option<usize>| match *above {
        Some(m) if m == motor => Some(carrier),
        Some(m) if m == carrier => Some(motor),
        other => other,
    };
    let mut swapped: Vec<_> = parent.iter().map(change).collect();
    swapped[motor] = parent[carrier];
    swapped[carrier] = Some(motor);
    Some(swapped)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        Track,
        init::{blank_fit, on_ray},
    };
    use mechanism::JointKind;
    use nalgebra::{Unit, Vector3};

    /// A machine with two branches, and a point on each link that stays where it is.
    fn branched() -> (Fit, Observations) {
        let motors: Vec<Vec<f64>> = (0..12)
            .map(|pose| {
                let turn = |motor: usize| 0.4 * ((pose * (motor + 1)) as f64).sin();
                (0..5).map(turn).collect()
            })
            .collect();
        let place = |track: usize| [500.0 + 40.0 * track as f64, 300.0 + 9.0 * track as f64];
        let tracks = (0..10).map(|t| Track::new(0, vec![Some(place(t)); motors.len()]));
        let seen = Observations {
            picture_sizes: vec![[1280.0, 720.0]],
            tracks: tracks.collect(),
            motors,
        };
        let structure = Structure {
            parent: vec![None, Some(0), None, Some(2), Some(3)],
            link_of_track: (0..10).map(|track| Some(track % 5)).collect(),
            kinds: vec![JointKind::Rotating; 5],
            drives: (0..5).map(|motor| vec![(motor, 1.0)]).collect(),
            notes: vec![None; 5],
        };
        let mut fit = blank_fit(&seen, &structure, 0.95, false, 0.4);
        for (index, screw) in fit.screws.iter_mut().enumerate() {
            let tilt = Vector3::new(index as f64, 1.0, 2.0 - index as f64);
            screw.direction = Unit::new_normalize(tilt);
        }
        for track in 0..10 {
            fit.points[track] = Some(on_ray(&fit.lenses[0], place(track), 1.0));
        }
        fit.solved[4] = false;
        (fit, seen)
    }

    #[test]
    fn the_short_way_gives_the_same_error_as_the_whole_way() {
        let (fit, seen) = branched();
        let now = Placement::new(&fit, &seen, 1.6);
        for parent in changes(&fit.structure.parent) {
            let mut trial = fit.clone();
            trial.structure.parent = parent.clone();
            let whole = Placement::new(&trial, &seen, 1.6).total;
            let short = now.cost_with(&fit, &seen, &parent, f64::INFINITY);
            assert!((whole - short).abs() < 1e-9 * whole, "{parent:?}");
            assert_eq!(
                now.cost_with(&fit, &seen, &parent, 0.5 * whole),
                f64::INFINITY
            );
        }
    }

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

    #[test]
    fn a_joint_and_its_carrier_change_places() {
        let parent = [None, Some(0), Some(1), Some(2), Some(1)];
        let turned = vec![None, Some(2), Some(0), Some(1), Some(2)];
        assert_eq!(swapped(&parent, 2), Some(turned.clone()));
        assert_eq!(swapped(&parent, 0), None);
        assert!(changes(&parent).contains(&turned));
    }
}
