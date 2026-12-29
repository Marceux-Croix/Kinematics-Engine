//! Builds the machines that could move three or more parts with one motor: a closed loop
//! of links, and a branch in which gears turn each part.
//!
//! One part, the crank, turns with the motor. The motion of every other part is found
//! without a word about its joints. Then a pin shows as a place that two parts share. A part
//! that has a pin to the crank and one to a part that turns about a fixed place closes a
//! loop.

use crate::{
    Fit, Pin, Screw,
    bodies::Group,
    pins::{PlaneMotion, SharedPlace},
};
use mechanism::JointKind;
use nalgebra::{Point2, Point3, Unit};

/// A pin or a fixed place counts as possible when the parts stay together within this many
/// times the noise. The final choice is made later, with all the data.
const POSSIBLE: f64 = 12.0;

/// The machines that could be, as starts for the solver.
#[derive(Default)]
pub(crate) struct Candidates {
    pub closed: Vec<Fit>,
    pub geared: Vec<Fit>,
}

/// `crank` is an answer in which `joint` carries its own points only, and `turns` are its
/// turns. `followers` are the other parts that its motor moves.
pub(crate) fn candidates(
    crank: &Fit,
    joint: usize,
    turns: &[f64],
    followers: &[Group],
    noise: f64,
) -> Candidates {
    let axis = crank.screws[joint];
    if axis.slides() {
        // The parts of such a linkage turn about axes that the slide does not show.
        return Candidates::default();
    }
    let frame = Frame(axis);
    let crank_motion = PlaneMotion::about(&frame.flat(&axis.through), turns.to_vec());
    let depth = middle_depth(crank);
    let pixels = |shared: &SharedPlace| shared.apart * crank.lenses[0].focal / depth;
    let is_possible = |shared: &SharedPlace| pixels(shared) < POSSIBLE * noise;

    let mut candidates = Candidates::default();
    for (index, coupler) in followers.iter().enumerate() {
        let on_crank = crank_motion.pinned_to(&plane(coupler)).filter(is_possible);
        let Some(on_crank) = on_crank else { continue };
        let sized = plane(coupler).resized(on_crank.size);
        for (_, rocker) in followers.iter().enumerate().filter(|(o, _)| *o != index) {
            let center = plane(rocker).fixed_place().filter(is_possible);
            let meet = sized.pinned_to(&plane(rocker)).filter(is_possible);
            let (Some(center), Some(meet)) = (center, meet) else {
                continue;
            };
            let mut fit = crank.clone();
            let carrier = crank.structure.parent[joint];
            let first = fit.screws.len();
            let screw = |place: &Point2<f64>, size: f64| Screw {
                through: frame.lift(&(place * size)),
                ..axis
            };
            fit.add_joint(Some(joint), vec![], screw(&on_crank.place, 1.0), 1.0);
            let points = &coupler.motion.points;
            fit.carry(first, &coupler.tracks, points, on_crank.size);
            fit.add_joint(carrier, vec![], screw(&center.place, meet.size), 1.0);
            let points = &rocker.motion.points;
            fit.carry(first + 1, &rocker.tracks, points, meet.size);
            fit.pins.push(Pin {
                links: [first, first + 1].map(Some),
                axis: screw(&meet.place, 1.0),
            });
            fit.parallel
                .extend([first, first + 1].map(|added| [joint, added]));
            candidates.closed.push(fit);
        }
    }
    candidates.geared = geared(crank, joint, followers, &crank_motion, &frame, turns);
    candidates
}

/// Every follower turns through a gear. Each one may sit on the crank or beside it, and all
/// ways that are possible come back.
fn geared(
    crank: &Fit,
    joint: usize,
    followers: &[Group],
    crank_motion: &PlaneMotion,
    frame: &Frame,
    turns: &[f64],
) -> Vec<Fit> {
    let mut starts = vec![crank.clone()];
    for follower in followers {
        let beside = plane(follower).fixed_place();
        let beside = beside.map(|shared| (crank.structure.parent[joint], shared, 0.0));
        let on_crank = crank_motion.pinned_to(&plane(follower));
        let on_crank = on_crank.map(|shared| (Some(joint), shared, 1.0));
        let ways: Vec<_> = beside.into_iter().chain(on_crank).collect();
        let with = |fit: &Fit, (carrier, shared, base): &(Option<usize>, SharedPlace, f64)| {
            let mut fit = fit.clone();
            let rate = rate(&follower.motion.turns, turns) - base;
            let direction = frame.0.direction.into_inner() * rate.signum();
            let screw = Screw {
                kind: JointKind::Rotating,
                direction: Unit::new_normalize(direction),
                through: frame.lift(&shared.place),
            };
            // The gear starts from the drive of the crank, which may have a ratio itself.
            let ratio = (rate.abs() * crank.ratios[joint]).max(1e-3);
            let added = fit.screws.len();
            fit.add_joint(
                *carrier,
                crank.structure.drives[joint].clone(),
                screw,
                ratio,
            );
            fit.parallel.push([joint, added]);
            let points = &follower.motion.points;
            fit.carry(added, &follower.tracks, points, shared.size);
            fit
        };
        starts = starts
            .iter()
            .flat_map(|fit| ways.iter().map(|way| with(fit, way)).collect::<Vec<_>>())
            .collect();
    }
    starts
}

/// The usual change of one turn with another.
fn rate(turns: &[f64], with: &[f64]) -> f64 {
    let both: f64 = turns.iter().zip(with).map(|(a, b)| a * b).sum();
    both / with.iter().map(|b| b * b).sum::<f64>()
}

fn plane(group: &Group) -> PlaneMotion {
    PlaneMotion {
        turns: group.motion.turns.clone(),
        shifts: group.motion.shifts.clone(),
    }
}

fn middle_depth(fit: &Fit) -> f64 {
    let depths: Vec<f64> = fit.points.iter().flatten().map(|point| point.z).collect();
    depths.iter().sum::<f64>() / depths.len().max(1) as f64
}

/// The plane square to an axis, through its place.
struct Frame(Screw);

impl Frame {
    fn flat(&self, point: &Point3<f64>) -> Point2<f64> {
        let [a, b] = self.0.sideways();
        Point2::new(point.coords.dot(&a), point.coords.dot(&b))
    }

    fn lift(&self, point: &Point2<f64>) -> Point3<f64> {
        let [a, b] = self.0.sideways();
        let along = self.0.direction.into_inner();
        Point3::from(a * point.x + b * point.y + along * self.0.through.coords.dot(&along))
    }
}
