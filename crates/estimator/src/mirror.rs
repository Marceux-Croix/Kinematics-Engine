//! Looks for a second answer that explains the pictures nearly as well.
//!
//! A small part far from the camera looks almost the same when near and far are
//! swapped and its joints turn the other way. Both answers are solved and
//! compared, so that a wrong one is never reported as certain.

use crate::{
    Fit, Observations, Screw,
    front::bring_to_front,
    solver::{Options, solve, total_cost},
};
use nalgebra::{Point3, Unit, Vector3};

/// The better answer must win by this many squared standard deviations. A chance
/// win of this size has odds of about 1 in 2000.
const CLEAR_WIN: f64 = 12.0;
/// Answers whose axes differ by less than this (radians) are the same answer.
const SAME_AXIS: f64 = 0.05;

/// Takes a mirrored answer where it fits better, then notes each joint for which
/// both answers remain possible.
pub(crate) fn settle_mirrors(
    mut fit: Fit,
    seen: &Observations,
    rough: &Options,
    options: &Options,
) -> Fit {
    let mut rivals = vec![None; fit.screws.len()];
    for motor in 0..fit.screws.len() {
        if !fit.solved[motor] {
            continue;
        }
        let Some(twin) = mirrored(&fit, motor) else {
            continue;
        };
        // The swapped start is rough. Points far off must pull it into place first.
        let mut twin = solve(twin, seen, rough);
        bring_to_front(&mut twin, seen);
        let twin = solve(solve(twin, seen, rough), seen, options);
        let noise = (fit.pixel_error.min(twin.pixel_error) / 1.177).powi(2);
        let lead = (total_cost(&twin, seen, options) - total_cost(&fit, seen, options)) / noise;
        let better = if lead < 0.0 { &twin } else { &fit };
        let other = if lead < 0.0 { &fit } else { &twin };
        for joint in beyond(&fit, motor) {
            let turn = better.screws[joint]
                .direction
                .angle(&other.screws[joint].direction);
            if turn > SAME_AXIS {
                rivals[joint] = (lead.abs() < CLEAR_WIN).then_some(turn);
            }
        }
        if lead < 0.0 {
            fit = twin;
        }
    }
    fit.rivals = rivals;
    fit
}

/// The joint and every solved joint that it carries.
fn beyond(fit: &Fit, motor: usize) -> Vec<usize> {
    (0..fit.screws.len())
        .filter(|&joint| fit.solved[joint] && fit.structure.chain(joint).contains(&motor))
        .collect()
}

/// Swaps near and far for everything that the joint carries.
pub(crate) fn mirrored(fit: &Fit, motor: usize) -> Option<Fit> {
    let joints = beyond(fit, motor);
    let on_part = |track: usize| {
        fit.uses(track) && fit.structure.link_of_track[track].is_some_and(|m| joints.contains(&m))
    };
    let tracks: Vec<usize> = (0..fit.points.len()).filter(|&t| on_part(t)).collect();
    let places: Vec<Point3<f64>> = tracks.iter().filter_map(|&t| fit.points[t]).collect();
    if places.is_empty() {
        return None;
    }
    let middle = places.iter().map(|p| p.coords).sum::<Vector3<f64>>() / places.len() as f64;
    let sight = middle.normalize();
    // Each point keeps its line of sight, so the reference picture is unchanged.
    let swap = |point: Point3<f64>| {
        let depth = point.coords.dot(&sight);
        point * ((2.0 * middle.norm() - depth) / depth)
    };
    let mut twin = Fit {
        covariance: None,
        ..fit.clone()
    };
    for &track in &tracks {
        twin.points[track] = fit.points[track].map(swap);
    }
    for &joint in &joints {
        let screw = fit.screws[joint].nearest_to(&middle.into());
        let along = sight * screw.direction.dot(&sight);
        let turned = along * 2.0 - screw.direction.into_inner();
        // A mirror turns the sense of a rotation around, but not that of a slide.
        let turned = if screw.slides() { -turned } else { turned };
        twin.screws[joint] = Screw {
            direction: Unit::new_normalize(turned),
            through: swap(screw.through),
            ..screw
        };
    }
    Some(twin)
}
