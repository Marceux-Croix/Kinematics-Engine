//! A quick test for a second part on one motor: does one more motion explain the points that do
//! not follow the joint?
//!
//! What goes in: an answer and the points that do not follow a joint. What comes out: yes or
//! no. The cameras and the known joints stay as they are, so this takes a small share of the
//! time of a whole solution. Points that only slid along an outline follow no common motion, so
//! they give no.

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

/// A point follows when its usual error is less than this many times the noise.
const FOLLOWS: f64 = 2.0;
/// The new motion must explain at least this share of the points that do not follow.
const GOOD_PART: f64 = 0.35;
/// When no joint is known, a second part is likely only when more than this share of all points
/// on the machine does not follow.
const LARGE_PART: f64 = 0.4;

/// Returns whether a second part on the motor of `joint` is likely. `lost` are the points that
/// do not follow the joint. `single` has poses in which each joint moves alone, and `noise` is
/// the usual tracking error in pixels.
pub(crate) fn may_have_second_part(
    fit: &Fit,
    seen: &Observations,
    single: &Observations,
    joint: usize,
    lost: &[usize],
    noise: f64,
) -> bool {
    if (0..fit.solved.len()).all(|joint| fit.doubt(joint).is_some()) {
        // The cameras are not known, so they cannot help to judge. A whole solution is then
        // worth its time only when the joint loses a large part of all points.
        let on_machine = fit.structure.link_of_track.iter().flatten().count();
        return lost.len() as f64 > LARGE_PART * on_machine as f64;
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

/// Returns the same data with only the given tracks. The others are hidden.
fn only(seen: &Observations, tracks: &[usize]) -> Observations {
    let mut some = seen.clone();
    for (index, track) in some.tracks.iter_mut().enumerate() {
        if !tracks.contains(&index) {
            track.pixels.fill(None);
        }
    }
    some
}

/// Returns the answer with one more joint on the motor of `joint`, which carries the given
/// points. Its axis is a placeholder.
fn with_joint(
    fit: &Fit,
    seen: &Observations,
    joint: usize,
    carrier: Option<usize>,
    kind: JointKind,
    points: &[usize],
) -> Fit {
    let mut next = fit.clone();
    let added = fit.screws.len();
    let screw = Screw {
        kind,
        direction: Vector3::z_axis(),
        through: Point3::origin(),
    };
    let drives = fit.structure.drives[joint].clone();
    next.add_joint(carrier, drives, screw, 1.0);
    for &track in points {
        next.structure.link_of_track[track] = Some(added);
        next.points[track] = None;
    }
    place_missing_points(&mut next, seen);
    next
}
