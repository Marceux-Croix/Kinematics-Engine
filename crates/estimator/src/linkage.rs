//! Builds the machines that could move three or more parts with one motor: a closed ring of
//! links, and a branch in which gears turn each part.
//!
//! What goes in: the part that turns with the motor (the crank), and the motions of the other
//! parts (the followers), about whose joints nothing is known yet. What comes out: complete
//! machines, as starts for the solver. A pin shows as a place that two parts share in every
//! pose. A part that has a pin to the crank (the coupler), and another pin to a part that turns
//! about a fixed place (the rocker), closes a ring. The step is needed because the solver can
//! improve the numbers of a machine but not change how its parts are connected.

use crate::{
    Fit, Pin, Screw,
    bodies::Group,
    pins::{PlaneMotion, SharedPlace},
};
use mechanism::JointKind;
use nalgebra::{Point2, Point3, Unit};

/// A pin or a fixed place counts as possible when the parts stay together within this many
/// times the noise. The limit is wide, because the final choice is made later with all the
/// data.
const POSSIBLE: f64 = 12.0;

/// The possible machines, as starts for the solver.
#[derive(Default)]
pub(crate) struct Candidates {
    /// Machines with a closed ring.
    pub closed: Vec<Fit>,
    /// Machines in which gears turn each part.
    pub geared: Vec<Fit>,
}

/// Builds all machines that are possible. `crank` is an answer in which `joint` carries its own
/// points only, and `turns` are the turns of the crank in radians. `followers` are the other
/// parts that the same motor moves. When the joint slides there are none.
pub(crate) fn candidates(
    crank: &Fit,
    joint: usize,
    turns: &[f64],
    followers: &[Group],
    noise: f64,
) -> Candidates {
    let axis = crank.screws[joint];
    if axis.slides() {
        // The parts of such a linkage turn about axes whose direction the slide does not show.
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

/// Returns the machines in which every follower turns through a gear. Each follower may sit on
/// the crank or beside it, and all combinations come back.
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
            // The motor drives the follower directly, so the ratio of the crank is part of the
            // gear ratio.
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

/// Returns how far one part turns for each radian of another one (least squares over the
/// poses).
fn rate(turns: &[f64], with: &[f64]) -> f64 {
    let both: f64 = turns.iter().zip(with).map(|(a, b)| a * b).sum();
    both / with.iter().map(|b| b * b).sum::<f64>()
}

/// Returns the motion of a part without its points.
fn plane(group: &Group) -> PlaneMotion {
    PlaneMotion {
        turns: group.motion.turns.clone(),
        shifts: group.motion.shifts.clone(),
    }
}

/// Returns the mean distance of all points from the first camera, along its line of view.
fn middle_depth(fit: &Fit) -> f64 {
    let depths: Vec<f64> = fit.points.iter().flatten().map(|point| point.z).collect();
    depths.iter().sum::<f64>() / depths.len().max(1) as f64
}

/// The plane at right angles to an axis, through the reference point of the axis.
struct Frame(Screw);

impl Frame {
    /// Returns the two coordinates of a point in the plane.
    fn flat(&self, point: &Point3<f64>) -> Point2<f64> {
        let [a, b] = self.0.sideways();
        Point2::new(point.coords.dot(&a), point.coords.dot(&b))
    }

    /// Returns the point in space for two coordinates in the plane.
    fn lift(&self, point: &Point2<f64>) -> Point3<f64> {
        let [a, b] = self.0.sideways();
        let along = self.0.direction.into_inner();
        Point3::from(a * point.x + b * point.y + along * self.0.through.coords.dot(&along))
    }
}
