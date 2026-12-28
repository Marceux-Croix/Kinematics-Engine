//! Decides which joints turn through gears.
//!
//! Small parts with few points cannot fix a gear ratio, and a free ratio then
//! pulls the axis with it. So each joint counts as driven one to one, unless the
//! pictures clearly ask for a gear.

use crate::{
    Fit, Observations,
    solver::{Options, covariance, fair_cost, solve},
};

/// A gear must lower the error by this many squared standard deviations for each
/// joint that has one.
const CLEAR_GAIN: f64 = 12.0;
/// A ratio this close to one (as a logarithm) counts as one. Small tracking errors
/// can look like this much, and real gears are farther from one.
const NO_GEAR: f64 = 0.06;

/// The fit with gears, where that is clearly better. `None` when one to one
/// explains the pictures.
pub(crate) fn with_gears(fit: &Fit, seen: &Observations, options: &Options) -> Option<Fit> {
    let mut geared = solve(all_geared(fit), seen, options);
    let covariance = covariance(&geared, seen, options);
    for motor in 0..geared.ratios.len() {
        let index = geared.screw_start(motor) + 4;
        let usual_error = covariance[(index, index)].max(0.0).sqrt();
        if geared.ratios[motor].ln().abs() < NO_GEAR.max(4.0 * usual_error) {
            geared.geared[motor] = false;
            geared.ratios[motor] = 1.0;
        }
    }
    let count = geared.geared.iter().filter(|geared| **geared).count();
    if count == 0 {
        return None;
    }
    let geared = solve(geared, seen, options);
    let noise = (geared.pixel_error / 1.177).powi(2);
    let gain = (fair_cost(fit, seen, options) - fair_cost(&geared, seen, options)) / noise;
    (gain > CLEAR_GAIN * count as f64).then_some(geared)
}

/// The same answer with every joint driven one to one.
pub(crate) fn without_gears(fit: &Fit, seen: &Observations, options: &Options) -> Fit {
    let direct = Fit {
        geared: vec![false; fit.geared.len()],
        ratios: vec![1.0; fit.ratios.len()],
        covariance: None,
        ..fit.clone()
    };
    solve(direct, seen, options)
}

/// The cost of an answer, with a charge for each gear so that the simpler of two
/// equal answers wins. `noise` is the usual tracking error in pixels.
pub(crate) fn cost_with_gears(
    fit: &Fit,
    seen: &Observations,
    options: &Options,
    noise: f64,
) -> f64 {
    let gears = fit.geared.iter().filter(|geared| **geared).count();
    fair_cost(fit, seen, options) + CLEAR_GAIN * noise * noise * gears as f64
}

fn all_geared(fit: &Fit) -> Fit {
    Fit {
        geared: fit.solved.clone(),
        covariance: None,
        ..fit.clone()
    }
}
