//! Decides whether a joint turns or slides.
//!
//! One screw motion describes both. A slide is the simpler one: it is a turn about an axis
//! that is infinitely far away. So a turn nearly always fits a little better, and it must
//! win clearly. A slide is only certain when an axis near the machine is clearly worse.
//! When neither is clear, the kind of the joint is not known. The idea of one screw with a
//! charge for the richer form is from the MoMa-SG paper (2026).

use crate::{
    Fit, Observations, Screw,
    gears::NO_GEAR,
    parallel::side_by_side,
    solver::{Options, fair_cost, solve},
};
use mechanism::JointKind;
use nalgebra::{Point3, Unit, Vector3};

/// An axis farther away than this many times the size of the machine is no part of it.
const FAR: f64 = 5.0;
/// The better kind must win by this many squared standard deviations.
const CLEAR_WIN: f64 = 12.0;
/// It must also lower the whole error by this share, because real tracks also have errors
/// that are not random.
const CLEAR_SHARE: f64 = 0.005;
/// Directions around a slide in which a far axis is tried.
const AROUND: usize = 8;

/// Checks each joint that may slide against its other kind.
pub(crate) fn settle_kinds(
    mut fit: Fit,
    seen: &Observations,
    may_slide: &[bool],
    rough: &Options,
    fine: &Options,
) -> Fit {
    let cost = |fit: &Fit| fair_cost(fit, seen, fine);
    let settle = |start: Fit| solve(solve(start, seen, rough), seen, fine);
    for motor in (0..may_slide.len()).filter(|&m| may_slide[m]) {
        let Some(middle) = middle_of(&fit, motor).filter(|_| fit.solved[motor]) else {
            continue;
        };
        let was_sliding = fit.screws[motor].slides();
        let slide = if was_sliding {
            fit.clone()
        } else {
            settle(as_slide(&fit, motor, &middle))
        };
        let far: Vec<Fit> = (0..AROUND)
            .map(|index| std::f64::consts::TAU * index as f64 / AROUND as f64)
            .map(|angle| about_far_axis(&slide, motor, &middle, angle))
            .collect();
        let cheapest = |fits: Vec<Fit>| fits.into_iter().min_by(|a, b| cost(a).total_cmp(&cost(b)));
        let Some(far) = cheapest(side_by_side(&far, |start| settle(start.clone()))) else {
            continue;
        };
        let turn = if was_sliding {
            let free = settle(with_gear(&far, motor, true));
            if free.ratios[motor].ln().abs() < NO_GEAR {
                settle(with_gear(&free, motor, false))
            } else {
                free
            }
        } else {
            fit.clone()
        };
        let [slide_cost, far_cost, turn_cost] = [&slide, &far, &turn].map(cost);
        let noise = (slide.pixel_error.min(turn.pixel_error) / 1.177).powi(2);
        let clear = (CLEAR_WIN * noise).max(CLEAR_SHARE * slide_cost.min(turn_cost));
        let turns = turn_cost + clear < slide_cost;
        let slides = !turns && slide_cost + clear < far_cost;
        // The error does not say which kind an unclear joint has. The simpler one stays.
        fit = if turns { turn } else { slide };
        fit.unclear_kind[motor] = !turns && !slides;
    }
    fit
}

/// The middle of all points that the joint carries.
fn middle_of(fit: &Fit, motor: usize) -> Option<Point3<f64>> {
    let carried = (0..fit.points.len()).filter(|&track| {
        fit.uses(track)
            && fit.structure.link_of_track[track]
                .is_some_and(|link| fit.structure.chain(link).contains(&motor))
    });
    let places: Vec<Vector3<f64>> = carried
        .filter_map(|t| Some(fit.points[t]?.coords))
        .collect();
    let sum = places.iter().sum::<Vector3<f64>>();
    (!places.is_empty()).then(|| (sum / places.len() as f64).into())
}

/// The largest distance of a point from the middle of the machine.
fn size(fit: &Fit) -> f64 {
    let used = (0..fit.points.len()).filter(|&track| fit.uses(track));
    let places: Vec<Point3<f64>> = used.filter_map(|track| fit.points[track]).collect();
    let middle = places.iter().map(|p| p.coords).sum::<Vector3<f64>>() / places.len() as f64;
    let away = places.iter().map(|p| (p.coords - middle).norm());
    away.fold(0.0, f64::max)
}

/// The joint slides the way that it moved the middle of its points at the start.
fn as_slide(fit: &Fit, motor: usize, middle: &Point3<f64>) -> Fit {
    let velocity = fit.screws[motor].velocity(middle) * fit.ratios[motor];
    let mut slide = Fit {
        covariance: None,
        ..fit.clone()
    };
    if let Some((direction, rate)) = Unit::try_new_and_get(velocity, 1e-9) {
        slide.screws[motor] = Screw {
            kind: JointKind::Sliding,
            direction,
            through: *middle,
        };
        slide.ratios[motor] = rate;
        slide.geared[motor] = false;
    }
    slide
}

/// The joint turns slowly about an axis as far away as an axis may be, so that its points
/// move as in the slide. The speed of the turn is held.
fn about_far_axis(slide: &Fit, motor: usize, middle: &Point3<f64>, angle: f64) -> Fit {
    let [a, b] = slide.screws[motor].sideways();
    let axis = a * angle.cos() + b * angle.sin();
    let along = slide.screws[motor].direction.into_inner();
    let distance = FAR * size(slide);
    let mut turn = Fit {
        covariance: None,
        ..slide.clone()
    };
    turn.screws[motor] = Screw {
        kind: JointKind::Rotating,
        direction: Unit::new_normalize(axis),
        through: middle - along.cross(&axis) * distance,
    };
    turn.ratios[motor] = slide.ratios[motor] / distance;
    turn.geared[motor] = false;
    turn
}

/// The same turn at a free speed, or at the speed of the motor.
fn with_gear(fit: &Fit, motor: usize, geared: bool) -> Fit {
    let mut turn = fit.clone();
    turn.geared[motor] = geared;
    if !geared {
        turn.ratios[motor] = 1.0;
    }
    turn
}
