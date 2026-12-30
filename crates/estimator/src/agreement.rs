//! Checks an answer by solving parts of the data on their own.
//!
//! What goes in: a finished answer and the observations. What comes out: for each joint, how
//! far the parts of the data disagree about its axis. The data is divided in two by the
//! direction of the motor movement, and in two by the place of the points. Real points of the
//! machine give the same axes from any part. Outlines that slide along smooth plastic pull each
//! part another way, although each part alone still looks well explained. So a small pixel
//! error is not enough, and this check is needed.

use crate::{
    Fit, Observations,
    flat_ring::{is_flat_ring, seen_through_usual_lens},
    init::FEWEST_POINTS,
    parallel::side_by_side,
    residuals::Motions,
    solver::{Options, solve},
    split_view::{cameras_disagree, most_points_lost},
    wild_points::{usual, usual_place},
};
use nalgebra::{Point3, Vector3};
use std::collections::BTreeMap;

/// Returns, for each joint, the largest angle in radians between its axis in the answer and its
/// axis from a part of the data. For a passive joint, differences of its position count too.
/// For parts on gears, differences of the places of the axes count: a hundredth of the size of
/// the machine as much as a hundredth of a radian. A joint that moves too few points gets
/// infinity, because nothing then speaks against any axis. So does every joint of a branch on
/// which two cameras contradict each other. For a flat ring, the second value is the tilt that all
/// axes share, and a solution with a usual lens counts as one more part.
pub(crate) fn disagreement(
    fit: &Fit,
    seen: &Observations,
    options: &Options,
) -> (Vec<f64>, Option<f64>) {
    let is_flat = is_flat_ring(fit);
    let mut tilt = is_flat.then_some(0.0_f64);
    let mut largest: Vec<f64> = (0..fit.screws.len())
        .map(|joint| match shows_its_axis(fit, joint) {
            true => 0.0,
            false => f64::INFINITY,
        })
        .collect();
    let solve_part = |part: &Observations| {
        let start = Fit {
            covariance: None,
            ..fit.clone()
        };
        solve(start, part, options)
    };
    let mut parts = parts(fit, seen);
    let mut answers = side_by_side(&parts, solve_part);
    if is_flat {
        answers.push(seen_through_usual_lens(fit, seen, options));
        parts.push(seen.clone());
    }
    for (part, alone) in parts.iter().zip(answers) {
        for (motor, largest) in largest.iter_mut().enumerate() {
            let turn = fit.screws[motor]
                .direction
                .angle(&alone.screws[motor].direction);
            match &mut tilt {
                Some(tilt) => *tilt = tilt.max(turn),
                None => *largest = largest.max(turn),
            }
        }
        for (joint, apart) in passive_apart(fit, &alone, seen) {
            largest[joint] = largest[joint].max(apart);
        }
        let apart = places_apart(fit, &alone, part);
        for joint in side_by_side_gears(fit) {
            largest[joint] = largest[joint].max(apart);
        }
    }
    // When two cameras contradict each other on a branch, its axes are not known.
    for base in (0..fit.screws.len()).filter(|&joint| fit.structure.parent[joint].is_none()) {
        let is_split = match is_flat {
            true => most_points_lost(fit, seen),
            false => cameras_disagree(fit, seen, base),
        };
        if is_split {
            for (joint, largest) in largest.iter_mut().enumerate() {
                if fit.structure.chain(joint)[0] == base {
                    *largest = f64::INFINITY;
                }
            }
        }
    }
    (largest, tilt)
}

/// Returns whether the joint moves enough points to show its axis. A passive joint always
/// counts, because the closed ring also holds it.
fn shows_its_axis(fit: &Fit, joint: usize) -> bool {
    let moved = (0..fit.points.len()).filter(|&track| {
        let link = fit.structure.link_of_track[track];
        fit.uses(track) && link.is_some_and(|link| fit.structure.chain(link).contains(&joint))
    });
    fit.is_passive(joint) || moved.count() >= FEWEST_POINTS
}

/// Returns the joints that gears turn about parallel axes. Empty for a machine with closed
/// rings: there the places of the axes follow from the turns, so they need no check of their
/// own.
fn side_by_side_gears(fit: &Fit) -> Vec<usize> {
    if !fit.pins.is_empty() {
        return vec![];
    }
    let mut joints: Vec<usize> = fit.parallel.iter().flatten().copied().collect();
    joints.sort_unstable();
    joints.dedup();
    joints
}

/// Returns the largest difference between two answers in the places of the axes of a linkage,
/// as a share of the size of the linkage. Shifts along the axes do not count. The check is
/// needed because one camera can take a part that hardly turns for a small one that is near.
/// Only the points in `part`, the data of `other`, count, because the solution of `other` did
/// not move the rest.
fn places_apart(fit: &Fit, other: &Fit, part: &Observations) -> f64 {
    let joints = side_by_side_gears(fit);
    let Some((&first, rest)) = joints.split_first() else {
        return 0.0;
    };
    let shares = |fit: &Fit| -> Vec<f64> {
        let axis = &fit.screws[first];
        let across = |shift: Vector3<f64>| axis.direction.cross(&shift).norm();
        // A few points of a solution may lie far away, so the size comes from the usual
        // distance to the middle. From corner to corner, a machine is about six times as large
        // as that.
        let on_linkage = |track: &usize| {
            let link = fit.structure.link_of_track[*track];
            let is_seen = part.tracks[*track].pixels.iter().flatten().count() > 1;
            is_seen && fit.uses(*track) && link.is_some_and(|link| joints.contains(&link))
        };
        let own = (0..fit.points.len()).filter(on_linkage);
        let points: Vec<Point3<f64>> = own.filter_map(|track| fit.points[track]).collect();
        let middle = usual_place(&points).unwrap_or_default();
        let from_middle = points.iter().map(|point| across(point - middle));
        let size = 6.0 * usual(from_middle.collect()).unwrap_or(f64::INFINITY);
        let away = |&joint: &usize| across(fit.screws[joint].through - axis.through) / size;
        rest.iter().map(away).collect()
    };
    let both = shares(fit).into_iter().zip(shares(other));
    both.map(|(a, b)| (a - b).abs()).fold(0.0, f64::max)
}

/// Returns, for each passive joint, the largest difference of its position between two answers,
/// over all poses.
fn passive_apart(fit: &Fit, other: &Fit, seen: &Observations) -> Vec<(usize, f64)> {
    let passive = (0..fit.screws.len()).filter(|&joint| fit.is_passive(joint));
    let [ours, theirs] = [fit, other].map(|fit| Motions::new(fit, seen).loops);
    let apart = |joint: usize| {
        let both = ours.iter().zip(&theirs);
        let gaps = both.map(|(a, b)| (a.positions[joint] - b.positions[joint]).abs());
        (joint, gaps.fold(0.0, f64::max))
    };
    passive.map(apart).collect()
}

/// Returns four parts of the data: the poses on each side of the reference pose, and the points
/// on each side (left and right) of the middle of their link. The two kinds of parts overlap.
fn parts(fit: &Fit, seen: &Observations) -> Vec<Observations> {
    let side_of_pose = |pose: usize| -> bool {
        let moves = (0..seen.motor_count()).map(|motor| seen.moved(pose, motor));
        moves
            .max_by(|a, b| a.abs().total_cmp(&b.abs()))
            .is_some_and(|largest| largest > 0.0)
    };
    let by_pose = [true, false].map(|side| {
        seen.only_poses((1..seen.motors.len()).filter(|&pose| side_of_pose(pose) == side))
    });
    let is_right = on_the_right(fit, seen);
    let by_place = [true, false].map(|side| {
        let mut part = seen.clone();
        for (track, is_right) in part.tracks.iter_mut().zip(&is_right) {
            if is_right.is_some_and(|is_right| is_right != side) {
                track.pixels.fill(None);
            }
        }
        part
    });
    by_pose.into_iter().chain(by_place).collect()
}

/// Returns, for each track, whether its point is right of the middle of its link. `None` for a
/// track without a point or a link.
///
/// Each camera has its own middle. A camera that was bumped early saw only some of the joints
/// move, so the place of its points is not well known. With one middle for all, all of them could
/// be on one side, and that half of the data would say nothing about the other joints.
fn on_the_right(fit: &Fit, seen: &Observations) -> Vec<Option<bool>> {
    let place = |track: usize| {
        let group = (
            fit.structure.link_of_track[track]?,
            seen.tracks[track].camera,
        );
        Some((group, fit.points[track]?.x))
    };
    let places: Vec<_> = (0..seen.tracks.len()).map(place).collect();
    let mut sums: BTreeMap<(usize, usize), (f64, f64)> = BTreeMap::new();
    for (group, x) in places.iter().flatten() {
        let (sum, count) = sums.entry(*group).or_default();
        (*sum, *count) = (*sum + x, *count + 1.0);
    }
    let is_right = |(group, x): ((usize, usize), f64)| {
        let (sum, count) = sums[&group];
        x > sum / count
    };
    places
        .into_iter()
        .map(|place| place.map(is_right))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        Structure, Track,
        init::{blank_fit, fine_options},
    };
    use mechanism::JointKind;

    #[test]
    fn a_joint_without_points_is_never_agreed_on() {
        let structure = Structure {
            parent: vec![None],
            kinds: vec![JointKind::Rotating],
            drives: vec![vec![(0, 1.0)]],
            notes: vec![None],
            link_of_track: vec![Some(0); 5],
        };
        let seen = Observations {
            picture_sizes: vec![[1280.0, 720.0]],
            motors: vec![vec![0.0], vec![0.1], vec![-0.1]],
            tracks: vec![Track::new(0, vec![Some([641.0, 360.0]); 3]); 5],
        };
        let none = blank_fit(&seen, &structure, 0.95, false, 0.4);
        assert_eq!(
            disagreement(&none, &seen, &fine_options(0.4)),
            (vec![f64::INFINITY], None)
        );
    }

    /// The points of the second camera seem to lie far to the right, as after a bump.
    #[test]
    fn each_half_of_the_points_has_points_of_every_camera() {
        let structure = Structure {
            parent: vec![None],
            kinds: vec![JointKind::Rotating],
            drives: vec![vec![(0, 1.0)]],
            notes: vec![None],
            link_of_track: vec![Some(0); 8],
        };
        let track = |index: usize| Track::new(index / 4, vec![Some([641.0, 360.0]); 3]);
        let seen = Observations {
            picture_sizes: vec![[1280.0, 720.0]; 2],
            motors: vec![vec![0.0], vec![0.1], vec![-0.1]],
            tracks: (0..8).map(track).collect(),
        };
        let mut fit = blank_fit(&seen, &structure, 0.95, false, 0.4);
        for (index, point) in fit.points.iter_mut().enumerate() {
            let x = (index % 4) as f64 + 100.0 * (index / 4) as f64;
            *point = Some(Point3::new(x, 0.0, 1.0));
        }
        let halves = on_the_right(&fit, &seen);
        assert_eq!(halves[..4], halves[4..]);
        assert_eq!(halves[..4], [false, false, true, true].map(Some));
    }
}
