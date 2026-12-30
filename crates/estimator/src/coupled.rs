//! Finds parts that one motor moves in different ways, for example the two jaws of a gripper.
//!
//! What goes in: an answer with one joint for a motor, and the points that this motor moves.
//! What comes out: the joints that do not explain their points, and ways to divide these points
//! between two joints. When many points do not follow the joint, they may be on a second part.
//! The points are divided by their speed in the picture, and the machine is solved again with
//! two joints that share the motor (in `answer`). The two may sit side by side, or one may
//! carry the other.

use crate::{
    Fit, Observations, Structure, reassign::usual_error, residuals::Motions,
    separate::largest_moves, structure::responses_to,
};
use nalgebra::{Matrix2, SymmetricEigen, Vector2};

/// A part needs this many points of its own.
pub(crate) const FEWEST: usize = 8;
/// This many points that go the other way are enough to doubt that a slow joint is one part.
const FEWEST_TO_DOUBT: usize = 4;
/// A joint is looked at again when more than this share of its points does not follow it.
const MANY: f64 = 0.2;
/// A point does not follow when its usual error is at least this many times the noise.
const FAR_OFF: f64 = 3.0;
/// A free gear ratio can bend one joint to the motion of two parts. All its points then miss by
/// a little, usually by more than this many times the noise. The right joint misses by about
/// 1.2 times.
const STRAINED: f64 = 1.4;
/// Only a turn smaller than this (radians, 7 degrees) can look like parts that slide. Real
/// tracks also miss by more than the noise, so joints that turn farther are not judged by their
/// error.
const SMALL_TURN: f64 = 0.12;
/// Rounds of the division into two groups.
const ROUNDS: usize = 10;
/// How many cameras after the first have their groups matched in both ways. Each one doubles
/// the work.
const MOST_MATCHED: usize = 2;

/// Returns the joints that leave at least `fewest` of their points unexplained, and more than a
/// fifth of them, together with these points. `structure` holds what the points showed before
/// the machine was solved.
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

/// Returns the joints with a very slow gear whose points usually miss by more than the noise
/// explains. Such a joint often stands for two parts.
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
    slow_joints(fit, seen)
        .into_iter()
        .filter(|&joint| is_strained(fit.ratios[joint] * reach[joint], usual_miss(joint) / noise))
        .collect()
}

/// Returns the joints with a free gear ratio that turn so little that their points could also
/// slide.
pub(crate) fn slow_joints(fit: &Fit, seen: &Observations) -> Vec<usize> {
    let reach = largest_moves(seen);
    (0..fit.solved.len())
        .filter(|&joint| fit.has_gear(joint) && fit.ratios[joint] * reach[joint] < SMALL_TURN)
        .collect()
}

/// Returns whether a joint turns little and still misses. `turn` is its largest turn in
/// radians, and `miss` the usual error of its points as a multiple of the noise.
fn is_strained(turn: f64, miss: f64) -> bool {
    turn < SMALL_TURN && miss > STRAINED
}

/// Returns the points on the link of a joint that clearly move with its motor.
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

/// Returns the structures in which the points of one joint belong to two joints with the same
/// motor. For each division of the points there are two: side by side, and the new joint on the
/// old one. The new joint is the last one in each.
pub(crate) fn split(
    structure: &Structure,
    single: &Observations,
    joint: usize,
    noise: f64,
) -> Vec<Structure> {
    let added = structure.parent.len();
    let carrier = structure.parent[joint];
    let mut ways = vec![];
    for on_second in groupings(structure, single, joint, noise) {
        for parent in [carrier, Some(joint)] {
            let mut next = structure.clone();
            next.parent.push(parent);
            next.kinds.push(structure.kinds[joint]);
            next.drives.push(structure.drives[joint].clone());
            for &track in &on_second {
                next.link_of_track[track] = Some(added);
            }
            ways.push(next);
        }
    }
    ways
}

/// Returns the sets of points that may be on a second part. Each camera divides its own points
/// into a faster and a slower group. The same part can move fast in one picture and slowly in
/// another, so there is one set for each way to match the groups of the cameras.
fn groupings(
    structure: &Structure,
    single: &Observations,
    joint: usize,
    noise: f64,
) -> Vec<Vec<usize>> {
    let own = own_points(structure, single, joint, noise);
    let split_of = |camera: usize| -> Option<[Vec<usize>; 2]> {
        let own: Vec<usize> = own
            .iter()
            .copied()
            .filter(|&t| single.tracks[t].camera == camera)
            .collect();
        let rates: Vec<Vector2<f64>> = own.iter().map(|&t| rate(single, joint, t)).collect();
        let is_faster = two_groups(&rates, FEWEST)?;
        let group = |wanted: bool| {
            let both = own.iter().zip(&is_faster);
            both.filter(|(_, faster)| **faster == wanted)
                .map(|(track, _)| *track)
                .collect()
        };
        Some([group(true), group(false)])
    };
    // The points of a camera that sees no two groups stay where they are.
    let mut splits = (0..single.picture_sizes.len()).filter_map(split_of);
    let Some([first, _]) = splits.next() else {
        return vec![];
    };
    let mut ways = vec![first];
    for [faster, slower] in splits.take(MOST_MATCHED) {
        let with = |way: &Vec<usize>, more: &Vec<usize>| [way.clone(), more.clone()].concat();
        ways = ways
            .iter()
            .flat_map(|way| [with(way, &faster), with(way, &slower)])
            .collect();
    }
    ways
}

/// Returns whether some camera sees two groups of points of the joint go in opposite
/// directions. When the joint also turns very slowly, it can stand for two parts that slide
/// apart.
pub(crate) fn goes_two_ways(
    structure: &Structure,
    single: &Observations,
    joint: usize,
    noise: f64,
) -> bool {
    let own = own_points(structure, single, joint, noise);
    let is_opposite = |camera: usize| {
        let own = own.iter().filter(|&&t| single.tracks[t].camera == camera);
        let rates: Vec<Vector2<f64>> = own.map(|&t| rate(single, joint, t)).collect();
        two_groups(&rates, FEWEST_TO_DOUBT)
            .is_some_and(|is_faster| are_opposite(&rates, &is_faster))
    };
    (0..single.picture_sizes.len()).any(is_opposite)
}

/// Returns whether the mean speeds of the two groups point in opposite directions, more than 90
/// degrees apart.
fn are_opposite(rates: &[Vector2<f64>], is_faster: &[bool]) -> bool {
    let sum = |wanted: bool| -> Vector2<f64> {
        let both = rates.iter().zip(is_faster);
        both.filter(|(_, faster)| **faster == wanted)
            .map(|(rate, _)| rate)
            .sum()
    };
    sum(true).dot(&sum(false)) < 0.0
}

/// Returns the shift of a point in the picture, in pixels, for each unit of joint movement
/// (least squares over the poses in which the joint moves alone).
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

/// Divides the points into two groups by their speeds. Returns for each point whether it is in
/// the group that moves faster. `None` when a group has fewer than `fewest` points.
fn two_groups(rates: &[Vector2<f64>], fewest: usize) -> Option<Vec<bool>> {
    let mean = |values: &[Vector2<f64>]| values.iter().sum::<Vector2<f64>>() / values.len() as f64;
    if rates.len() < 2 * fewest {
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
            if group.len() < fewest {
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

/// Returns whether both joints of a motor carry a part that is known: enough points, and no
/// doubt.
pub(crate) fn is_sure(fit: &Fit, joints: [usize; 2]) -> bool {
    have_points(fit, joints) && joints.into_iter().all(|joint| fit.doubt(joint).is_none())
}

/// Returns whether both joints carry enough points to be parts.
pub(crate) fn have_points(fit: &Fit, joints: [usize; 2]) -> bool {
    joints.into_iter().all(|joint| {
        let own = (0..fit.points.len())
            .filter(|&t| fit.uses(t) && fit.structure.link_of_track[t] == Some(joint));
        own.count() >= FEWEST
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
        let groups = two_groups(&rates, FEWEST).unwrap();
        assert!(groups[..9].iter().all(|g| *g == groups[0]));
        assert!(groups[9..].iter().all(|g| *g != groups[0]));
        assert!(!groups[0], "the second jaw is the faster one");
        assert!(are_opposite(&rates, &groups));
        let one_way: Vec<_> = rates.iter().map(|r| Vector2::new(r.x.abs(), r.y)).collect();
        assert!(!are_opposite(&one_way, &groups));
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
        assert_eq!(two_groups(&rates, FEWEST), None);
    }

    #[test]
    fn a_jaw_that_shows_few_points_still_puts_one_slow_turn_in_doubt() {
        let mut rates = vec![Vector2::new(13.0, -3.0); 27];
        rates.extend([Vector2::new(-12.0, 2.5); 6]);
        let groups = two_groups(&rates, FEWEST_TO_DOUBT).unwrap();
        assert!(are_opposite(&rates, &groups));
    }
}
