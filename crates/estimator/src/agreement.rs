//! Checks an answer by solving parts of the data on their own.
//!
//! Points that belong to the arm give the same axes from any part of the data.
//! Outlines that slide along smooth plastic pull each part another way, although
//! each part alone still looks well explained.

use crate::{
    Fit, Observations,
    init::FEWEST_POINTS,
    parallel::side_by_side,
    residuals::Motions,
    solver::{Options, solve},
    split_view::cameras_disagree,
    wild_points::{usual, usual_place},
};
use nalgebra::{Point3, Vector3};

/// For each joint, how far apart (in radians) the parts put its axis, measured
/// from the answer to all the data. For parts on gears the places of the axes count too: a
/// hundredth of its size as much as a hundredth of a radian. Infinite for a joint that moves too
/// few points: all parts then agree, because nothing speaks against any axis.
pub(crate) fn disagreement(fit: &Fit, seen: &Observations, options: &Options) -> Vec<f64> {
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
    let parts = parts(fit, seen);
    for (part, alone) in parts.iter().zip(side_by_side(&parts, solve_part)) {
        for (motor, largest) in largest.iter_mut().enumerate() {
            let turn = fit.screws[motor]
                .direction
                .angle(&alone.screws[motor].direction);
            *largest = largest.max(turn);
        }
        for (joint, apart) in passive_apart(fit, &alone, seen) {
            largest[joint] = largest[joint].max(apart);
        }
        let apart = places_apart(fit, &alone, part);
        for joint in side_by_side_gears(fit) {
            largest[joint] = largest[joint].max(apart);
        }
    }
    // Two cameras that contradict each other on a branch leave its axes open.
    for base in (0..fit.screws.len()).filter(|&joint| fit.structure.parent[joint].is_none()) {
        if cameras_disagree(fit, seen, base) {
            for (joint, largest) in largest.iter_mut().enumerate() {
                if fit.structure.chain(joint)[0] == base {
                    *largest = f64::INFINITY;
                }
            }
        }
    }
    largest
}

fn shows_its_axis(fit: &Fit, joint: usize) -> bool {
    let moved = (0..fit.points.len()).filter(|&track| {
        let link = fit.structure.link_of_track[track];
        fit.uses(track) && link.is_some_and(|link| fit.structure.chain(link).contains(&joint))
    });
    fit.is_passive(joint) || moved.count() >= FEWEST_POINTS
}

/// The joints that gears turn about parallel axes. Their places do not follow from their turns,
/// as those of a closed loop do.
fn side_by_side_gears(fit: &Fit) -> Vec<usize> {
    if !fit.pins.is_empty() {
        return vec![];
    }
    let mut joints: Vec<usize> = fit.parallel.iter().flatten().copied().collect();
    joints.sort_unstable();
    joints.dedup();
    joints
}

/// How far apart two answers put the axes of a linkage, at most, as a share of its size. Axes in
/// one direction say nothing about places. One camera can take a part that hardly turns for a
/// small one that is near. Only the points in `part` count, the data of `other`: the rest stayed
/// where they were.
fn places_apart(fit: &Fit, other: &Fit, part: &Observations) -> f64 {
    let joints = side_by_side_gears(fit);
    let Some((&first, rest)) = joints.split_first() else {
        return 0.0;
    };
    let shares = |fit: &Fit| -> Vec<f64> {
        let axis = &fit.screws[first];
        let across = |shift: Vector3<f64>| axis.direction.cross(&shift).norm();
        // A few points of a solution may lie far away, so only the usual distance counts. From
        // corner to corner, a machine is about six times as large.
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

/// How far apart two answers put each passive joint, at most, over all poses.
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

/// Four overlapping parts: poses on each side of the start, and points on each
/// side of the middle of their link.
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

    let links = fit.screws.len();
    let middles: Vec<Vector3<f64>> = (0..links)
        .map(|link| {
            let points: Vec<_> = (0..fit.points.len())
                .filter(|&track| fit.structure.link_of_track[track] == Some(link))
                .filter_map(|track| Some(fit.points[track]?.coords))
                .collect();
            points.iter().sum::<Vector3<f64>>() / points.len().max(1) as f64
        })
        .collect();
    let by_place = [true, false].map(|side| {
        let mut part = seen.clone();
        for (index, track) in part.tracks.iter_mut().enumerate() {
            if let (Some(point), Some(link)) =
                (fit.points[index], fit.structure.link_of_track[index])
                && (point.x > middles[link].x) != side
            {
                track.pixels.fill(None);
            }
        }
        part
    });
    by_pose.into_iter().chain(by_place).collect()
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
            [f64::INFINITY]
        );
    }
}
