//! A quick test for a second part on one motor: does one more motion explain the points that
//! do not follow the joint?
//!
//! The cameras and the known joints stay as they are, so this takes a small share of the
//! time of a whole solution. Points that slid along an outline follow no common motion.

use crate::{
    Fit, Observations, Screw,
    axis_start::best_axis,
    coupled::FEWEST,
    init::{options, place_missing_points},
    parallel::side_by_side,
    reassign::usual_error,
    residuals::Motions,
    solver::{Free, solve},
};
use mechanism::JointKind;
use nalgebra::{Point3, Vector3};

/// A point follows when it misses by less than this many times the noise.
const FOLLOWS: f64 = 2.0;
/// The new motion must explain at least this share of the lost points.
const GOOD_PART: f64 = 0.35;
const LARGE_PART: f64 = 0.4;

/// `lost` are the points that do not follow `joint`. `single` has poses in which each joint
/// moves alone.
pub(crate) fn may_have_second_part(
    fit: &Fit,
    seen: &Observations,
    single: &Observations,
    joint: usize,
    lost: &[usize],
    noise: f64,
) -> bool {
    if (0..fit.solved.len()).all(|joint| fit.doubt(joint).is_some()) {
        // The cameras are not known, so they cannot help to judge. A whole solution is worth
        // its time only when the joint fails for a large part of its points.
        let links = fit.structure.link_of_track.iter();
        let own = links.filter(|link| **link == Some(joint)).count();
        return lost.len() as f64 > LARGE_PART * own as f64;
    }
    let [seen, single] = [seen, single].map(|data| only(&data.with_copy_of(joint), lost));
    let single = single.only_poses(single.poses_of_motor_alone(joint));
    let ways: Vec<_> = [fit.structure.parent[joint], Some(joint)]
        .into_iter()
        .flat_map(|carrier| [JointKind::Rotating, JointKind::Sliding].map(|kind| (carrier, kind)))
        .collect();
    let explained = |&(carrier, kind): &(Option<usize>, JointKind)| {
        let trial = with_joint(fit, &seen, joint, carrier, kind, lost);
        let added = fit.screws.len();
        let free = options(noise, 15, 2.0, Free::ScrewAndPoints(added));
        let trial = solve(best_axis(trial, &single, added, lost, &free), &seen, &free);
        let motions = Motions::new(&trial, &seen);
        let follow = lost.iter().filter(|&&track| {
            trial.uses(track) && usual_error(&trial, &seen, &motions, track) < FOLLOWS * noise
        });
        follow.count()
    };
    let most = side_by_side(&ways, explained).into_iter().max();
    most.is_some_and(|most| most >= FEWEST && most as f64 >= GOOD_PART * lost.len() as f64)
}

/// The same data with only the given tracks. The others are hidden.
fn only(seen: &Observations, tracks: &[usize]) -> Observations {
    let mut some = seen.clone();
    for (index, track) in some.tracks.iter_mut().enumerate() {
        if !tracks.contains(&index) {
            track.pixels.fill(None);
        }
    }
    some
}

/// The answer with one more joint on the motor of `joint`, which carries the given points.
fn with_joint(
    fit: &Fit,
    seen: &Observations,
    joint: usize,
    carrier: Option<usize>,
    kind: JointKind,
    points: &[usize],
) -> Fit {
    let mut next = Fit {
        covariance: None,
        ..fit.clone()
    };
    let added = fit.screws.len();
    next.structure.parent.push(carrier);
    next.structure.kinds.push(kind);
    let same = next.structure.drives[joint].clone();
    next.structure.drives.push(same);
    next.screws.push(Screw {
        kind,
        direction: Vector3::z_axis(),
        through: Point3::origin(),
    });
    next.ratios.push(1.0);
    next.geared.push(false);
    next.solved.push(true);
    next.unclear_kind.push(false);
    next.rivals.push(None);
    next.disagreement.push(f64::INFINITY);
    for &track in points {
        next.structure.link_of_track[track] = Some(added);
        next.points[track] = None;
    }
    place_missing_points(&mut next, seen);
    next
}
