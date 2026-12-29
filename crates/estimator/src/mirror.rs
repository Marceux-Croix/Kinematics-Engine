//! Looks for a second answer that explains the pictures nearly as well.
//!
//! A small part far from the camera looks almost the same when near and far are
//! swapped and its joints turn the other way. Both answers are solved and
//! compared, so that a wrong one is never reported as certain.

use crate::{
    Fit, Observations, Screw,
    front::bring_to_front,
    solver::{Options, fair_cost, solve},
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
    let mut open = vec![];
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
        // A twin that loses points on the way must not win by that.
        let lead = (fair_cost(&twin, seen, options) - fair_cost(&fit, seen, options)) / noise;
        let better = if lead < 0.0 { &twin } else { &fit };
        let other = if lead < 0.0 { &fit } else { &twin };
        let is_open = lead.abs() < CLEAR_WIN;
        let before = open.len();
        for joint in beyond(&fit, motor) {
            let turn = better.screws[joint]
                .direction
                .angle(&other.screws[joint].direction);
            if turn > SAME_AXIS {
                rivals[joint] = is_open.then_some(turn);
                if is_open && open.len() == before {
                    open.push(without_others(other));
                }
            }
        }
        if lead < 0.0 {
            fit = twin;
        }
    }
    fit.rivals = rivals;
    // What an earlier call found is out of date.
    fit.others = open;
    fit
}

fn without_others(fit: &Fit) -> Fit {
    Fit {
        others: vec![],
        ..fit.clone()
    }
}

/// The joint and every solved joint that it carries. The parts of a linkage go together,
/// because their axes are parallel.
fn beyond(fit: &Fit, motor: usize) -> Vec<usize> {
    let pins = fit.pins.iter().map(|pin| pin.links);
    let ties = pins.chain(fit.parallel.iter().map(|pair| pair.map(Some)));
    let mut heads = vec![motor];
    for [one, other] in ties {
        for (here, there) in [(one, other), (other, one)] {
            let carried = |joint: usize| {
                let chain = fit.structure.chain(joint);
                heads.iter().any(|head| chain.contains(head))
            };
            if here.is_some_and(carried)
                && let Some(there) = there
                && !carried(there)
            {
                heads.push(there);
            }
        }
    }
    (0..fit.screws.len())
        .filter(|&joint| {
            let chain = fit.structure.chain(joint);
            fit.solved[joint] && heads.iter().any(|head| chain.contains(head))
        })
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
    let flipped = |screw: &Screw| {
        let screw = screw.nearest_to(&middle.into());
        let along = sight * screw.direction.dot(&sight);
        let turned = along * 2.0 - screw.direction.into_inner();
        // A mirror turns the sense of a rotation around, but not that of a slide.
        let turned = if screw.slides() { -turned } else { turned };
        Screw {
            direction: Unit::new_normalize(turned),
            through: swap(screw.through),
            ..screw
        }
    };
    for &joint in &joints {
        twin.screws[joint] = flipped(&fit.screws[joint]);
    }
    for pin in &mut twin.pins {
        if pin.links.iter().flatten().any(|link| joints.contains(link)) {
            pin.axis = flipped(&pin.axis);
        }
    }
    Some(twin)
}
