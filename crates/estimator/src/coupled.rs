//! Finds parts that one motor moves in different ways, for example the two jaws of a
//! gripper.
//!
//! When many points that a motor moves do not follow its joint, they may be on a second
//! part. The points are split by how they move, and the machine is solved again with two
//! joints that share the motor. The two may sit side by side, or one may carry the other.

use crate::{
    Fit, Observations, Structure, reassign::usual_error, residuals::Motions,
    separate::largest_moves, structure::responses_to,
};
use nalgebra::{Matrix2, SymmetricEigen, Vector2};

/// A part needs this many points of its own.
pub(crate) const FEWEST: usize = 8;
/// A joint is looked at again when this share of its points does not follow it.
const MANY: f64 = 0.2;
/// A point does not follow when it misses by this many times the noise.
const FAR_OFF: f64 = 3.0;
/// A gear can bend one joint to the motion of two parts. Its points then all miss by a
/// little: usually by this many times the noise. The right joint misses by about 1.2.
const STRAINED: f64 = 1.4;
/// Only a turn as small as this (radians, 7 degrees) can look like parts that slide. Real
/// tracks also miss by more than the noise, so faster joints are not judged this way.
const SMALL_TURN: f64 = 0.12;
const ROUNDS: usize = 10;

/// Joints that leave `fewest` or more of their points unexplained, and a good part of
/// them, with these points. `structure` holds what the points showed before the machine was
/// solved.
pub(crate) fn poor_joints(
    fit: &Fit,
    structure: &Structure,
    seen: &Observations,
    single: &Observations,
    noise: f64,
    fewest: usize,
) -> Vec<(usize, Vec<usize>)> {
    let motions = Motions::new(fit, seen);
    let is_lost = |track: &usize| {
        !fit.uses(*track) || usual_error(fit, seen, &motions, *track) >= FAR_OFF * noise
    };
    (0..fit.solved.len())
        .filter_map(|joint| {
            let own = own_points(structure, single, joint, noise);
            let lost: Vec<usize> = own.iter().copied().filter(is_lost).collect();
            let many = lost.len() >= fewest && lost.len() as f64 > MANY * own.len() as f64;
            many.then_some((joint, lost))
        })
        .collect()
}

/// Joints with a very slow gear whose points usually miss by more than the noise explains.
pub(crate) fn strained_joints(fit: &Fit, seen: &Observations, noise: f64) -> Vec<usize> {
    let motions = Motions::new(fit, seen);
    let reach = largest_moves(seen);
    let usual_miss = |joint: usize| {
        let own = (0..fit.points.len())
            .filter(|&t| fit.uses(t) && fit.structure.link_of_track[t] == Some(joint));
        let mut errors: Vec<f64> = own.map(|t| usual_error(fit, seen, &motions, t)).collect();
        errors.sort_by(f64::total_cmp);
        errors.get(errors.len() / 2).copied().unwrap_or(0.0)
    };
    (0..fit.solved.len())
        .filter(|&joint| fit.has_gear(joint))
        .filter(|&joint| is_strained(fit.ratios[joint] * reach[joint], usual_miss(joint) / noise))
        .collect()
}

/// `turn` is the largest turn of the joint, and `miss` counts in times the noise.
fn is_strained(turn: f64, miss: f64) -> bool {
    turn < SMALL_TURN && miss > STRAINED
}

/// Points on the link of a joint that clearly move with its motor.
pub(crate) fn own_points(
    structure: &Structure,
    single: &Observations,
    joint: usize,
    noise: f64,
) -> Vec<usize> {
    let moved = responses_to(single, joint, noise);
    (0..moved.len())
        .filter(|&t| moved[t] == Some(true) && structure.link_of_track[t] == Some(joint))
        .collect()
}

/// Ways in which the points of one joint can belong to two joints with the same motor. The
/// new joint is the last one in each.
pub(crate) fn split(
    structure: &Structure,
    single: &Observations,
    joint: usize,
    noise: f64,
) -> Vec<Structure> {
    let own = own_points(structure, single, joint, noise);
    let rates: Vec<Vector2<f64>> = own.iter().map(|&t| rate(single, joint, t)).collect();
    let Some(is_faster) = two_groups(&rates) else {
        return vec![];
    };
    let added = structure.parent.len();
    let with = |faster: usize, slower: usize, parents: [Option<usize>; 2]| {
        let mut next = structure.clone();
        next.parent.push(parents[1]);
        next.parent[joint] = parents[0];
        next.kinds.push(structure.kinds[joint]);
        next.drives.push(structure.drives[joint].clone());
        for (&track, is_faster) in own.iter().zip(&is_faster) {
            next.link_of_track[track] = Some(if *is_faster { faster } else { slower });
        }
        next
    };
    let carrier = structure.parent[joint];
    vec![
        with(added, joint, [carrier, carrier]),
        with(added, joint, [carrier, Some(joint)]),
    ]
}

/// The usual shift of a point for each unit of movement.
fn rate(single: &Observations, joint: usize, track: usize) -> Vector2<f64> {
    let pixels = &single.tracks[track].pixels;
    let (mut pull, mut square) = (Vector2::zeros(), 0.0);
    for pose in single.poses_of_motor_alone(joint) {
        if let (Some(from), Some(to)) = (pixels[0], pixels[pose]) {
            let amount = single.moved(pose, joint);
            pull += Vector2::new(to[0] - from[0], to[1] - from[1]) * amount;
            square += amount * amount;
        }
    }
    if square > 0.0 { pull / square } else { pull }
}

/// Puts the points into two groups by their speeds. Tells for each point whether it is in
/// the group that moves faster. `None` when a group is too small to be a part.
fn two_groups(rates: &[Vector2<f64>]) -> Option<Vec<bool>> {
    let mean = |values: &[Vector2<f64>]| values.iter().sum::<Vector2<f64>>() / values.len() as f64;
    if rates.len() < 2 * FEWEST {
        return None;
    }
    let middle = mean(rates);
    let spread: Matrix2<f64> = rates
        .iter()
        .map(|rate| (rate - middle) * (rate - middle).transpose())
        .sum();
    let eigen = SymmetricEigen::new(spread);
    let along = eigen
        .eigenvectors
        .column(eigen.eigenvalues.imax())
        .into_owned();
    let mut second: Vec<bool> = rates
        .iter()
        .map(|r| (r - middle).dot(&along) > 0.0)
        .collect();
    let mut centers = [middle; 2];
    for _ in 0..ROUNDS {
        for (index, center) in centers.iter_mut().enumerate() {
            let group = rates
                .iter()
                .zip(&second)
                .filter(|(_, s)| usize::from(**s) == index);
            let group: Vec<_> = group.map(|(rate, _)| *rate).collect();
            if group.len() < FEWEST {
                return None;
            }
            *center = mean(&group);
        }
        let nearer = |r: &Vector2<f64>| (r - centers[1]).norm() < (r - centers[0]).norm();
        second = rates.iter().map(nearer).collect();
    }
    let faster = centers[1].norm() > centers[0].norm();
    Some(second.into_iter().map(|s| s == faster).collect())
}

/// Whether both joints of a motor carry a part that is known: enough points, and no doubt.
pub(crate) fn is_sure(fit: &Fit, joints: [usize; 2]) -> bool {
    joints.into_iter().all(|joint| {
        let own = (0..fit.points.len())
            .filter(|&t| fit.uses(t) && fit.structure.link_of_track[t] == Some(joint));
        own.count() >= FEWEST && fit.doubt(joint).is_none()
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn jaws_that_open_are_two_groups() {
        let rates: Vec<_> = (0..20)
            .map(|n| {
                let speed = 40.0 + n as f64;
                Vector2::new(if n < 9 { speed } else { -speed }, 5.0)
            })
            .collect();
        let groups = two_groups(&rates).unwrap();
        assert!(groups[..9].iter().all(|g| *g == groups[0]));
        assert!(groups[9..].iter().all(|g| *g != groups[0]));
        assert!(!groups[0], "the second jaw is the faster one");
    }

    #[test]
    fn only_a_small_turn_that_misses_is_strained() {
        assert!(
            is_strained(0.04, 1.7),
            "two slides that look like a slow turn"
        );
        assert!(
            !is_strained(0.04, 1.2),
            "a slow gear that explains its points"
        );
        assert!(!is_strained(0.3, 1.9), "a usual gear on real tracks");
    }

    #[test]
    fn a_few_points_that_slipped_are_no_part() {
        let mut rates = vec![Vector2::new(50.0, 0.0); 30];
        rates[..5].fill(Vector2::new(-90.0, 0.0));
        assert_eq!(two_groups(&rates), None);
    }
}
