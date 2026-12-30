//! Decides whether a joint turns or slides.
//!
//! What goes in: an answer, and a list of the joints that may slide (`straight` finds them).
//! What comes out: the answer with the better kind for each of them, or a note that the kind is
//! not clear. The machine is calculated with the joint as a turn and as a slide, and the errors
//! are compared. A slide is the same as a turn about an axis that is infinitely far away. So a
//! turn nearly always fits a little better, and it must win clearly. A slide is certain only
//! when an axis near the machine is clearly worse. The idea of one screw for both kinds, with a
//! charge for the more flexible one, is from the MoMa-SG paper (2026).

use crate::{
    Fit, Observations, Screw,
    gears::NO_GEAR,
    parallel::side_by_side,
    solver::{Options, fair_cost, solve},
    wild_points::{used_points, usual_size},
};
use mechanism::JointKind;
use nalgebra::{Point3, Unit, Vector3};

/// An axis farther away than this many times the size of the machine cannot be part of it.
const FAR: f64 = 5.0;
/// The better kind must win by this many squared standard deviations of the pixel error.
const CLEAR_WIN: f64 = 12.0;
/// It must also lower the whole error by this share, because the errors of real tracks are not
/// all random.
const CLEAR_SHARE: f64 = 0.005;
/// A far axis is tried in this many directions around a slide.
const AROUND: usize = 8;

/// Compares each joint in `may_slide` with its other kind, and returns the answer with the
/// better one. `unclear_kind` is set when neither kind wins clearly.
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
        // The error does not show which kind an unclear joint has, so the simpler one stays.
        fit = if turns { turn } else { slide };
        fit.unclear_kind[motor] = !turns && !slides;
    }
    fit
}

/// Returns the mean place of all points that the joint moves, or `None` when there are none.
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

/// Returns the answer with the joint as a slide, in the direction and at the speed in which it
/// moved the middle of its points at the reference pose.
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

/// Returns the answer with the joint as a slow turn about an axis at the largest distance that
/// counts as part of the machine. The points move nearly as in the slide. `angle` says on which
/// side of the slide the axis is. The speed of the turn is held, so that the axis stays about
/// that far away.
fn about_far_axis(slide: &Fit, motor: usize, middle: &Point3<f64>, angle: f64) -> Fit {
    let [a, b] = slide.screws[motor].sideways();
    let axis = a * angle.cos() + b * angle.sin();
    let along = slide.screws[motor].direction.into_inner();
    let distance = FAR * usual_size(&used_points(slide)).unwrap_or(0.0);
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

/// Returns the same turn with a free gear ratio, or, when `geared` is false, with the ratio
/// one.
fn with_gear(fit: &Fit, motor: usize, geared: bool) -> Fit {
    let mut turn = fit.clone();
    turn.geared[motor] = geared;
    if !geared {
        turn.ratios[motor] = 1.0;
    }
    turn
}
