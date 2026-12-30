//! Decides which joints turn through gears, so that they turn faster or slower than their
//! motor.
//!
//! Small parts with few points hardly show a gear ratio, and a wrong ratio makes the axis wrong
//! too. So each joint counts as driven one to one, unless the pictures clearly ask for a gear.

use crate::{
    Fit, Observations,
    solver::{Options, covariance, fair_cost, solve},
};

/// A gear must lower the error by this many squared standard deviations for each joint that has
/// one.
const CLEAR_GAIN: f64 = 12.0;
/// It must also lower the whole error by this share. A lens that changes its focus leaves
/// errors that a wrong ratio can partly hide.
const CLEAR_SHARE: f64 = 0.005;
/// A ratio this close to one (as a logarithm, about 6 percent) counts as one. Small tracking
/// errors can look like this much, and real gears are farther from one.
pub(crate) const NO_GEAR: f64 = 0.06;

/// Returns the fit with gears on the joints that need them, when that is clearly better. `None`
/// when one to one explains the pictures.
pub(crate) fn with_gears(fit: &Fit, seen: &Observations, options: &Options) -> Option<Fit> {
    let mut geared = solve(all_geared(fit), seen, options);
    let covariance = covariance(&geared, seen, options);
    for motor in 0..geared.ratios.len() {
        if geared.screws[motor].slides() {
            continue;
        }
        let index = geared.screw_start(motor) + 4;
        let usual_error = covariance[(index, index)].max(0.0).sqrt();
        if geared.ratios[motor].ln().abs() < NO_GEAR.max(4.0 * usual_error) {
            geared.geared[motor] = false;
            geared.ratios[motor] = 1.0;
        }
    }
    let count = count_gears(&geared);
    if count == 0 {
        return None;
    }
    let geared = solve(geared, seen, options);
    let noise = geared.pixel_error / 1.177;
    let before = fair_cost(fit, seen, options);
    let gain = before - fair_cost(&geared, seen, options);
    (gain > charge(noise, before) * count as f64).then_some(geared)
}

/// Returns how many joints have a free gear ratio.
fn count_gears(fit: &Fit) -> usize {
    (0..fit.geared.len()).filter(|&m| fit.has_gear(m)).count()
}

/// Returns the same answer with every turning joint driven one to one, solved again.
pub(crate) fn without_gears(fit: &Fit, seen: &Observations, options: &Options) -> Fit {
    let screws = fit.screws.iter().zip(&fit.ratios);
    let ratios = screws.map(|(screw, ratio)| if screw.slides() { *ratio } else { 1.0 });
    let direct = Fit {
        geared: vec![false; fit.geared.len()],
        ratios: ratios.collect(),
        covariance: None,
        ..fit.clone()
    };
    solve(direct, seen, options)
}

/// Returns the cost of an answer with a charge for each gear, so that the simpler of two equal
/// answers wins. `noise` is the usual tracking error in pixels.
pub(crate) fn cost_with_gears(
    fit: &Fit,
    seen: &Observations,
    options: &Options,
    noise: f64,
) -> f64 {
    let gears = count_gears(fit);
    let cost = fair_cost(fit, seen, options);
    cost + charge(noise, cost) * gears as f64
}

/// Returns how much one gear must lower the cost to be believed.
fn charge(noise: f64, cost: f64) -> f64 {
    (CLEAR_GAIN * noise * noise).max(CLEAR_SHARE * cost)
}

/// Returns the answer with a free gear ratio for every solved joint. It is not solved again.
fn all_geared(fit: &Fit) -> Fit {
    Fit {
        geared: fit.solved.clone(),
        covariance: None,
        ..fit.clone()
    }
}
