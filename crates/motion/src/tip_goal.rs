//! Joint positions for a tip target, free of contact.

use crate::{ContactChecker, find_tip, reach_point_where};
use mechanism::Mechanism;
use nalgebra::Point3;
use thiserror::Error;

#[derive(Clone, Copy, Debug, Error, PartialEq, Eq)]
pub enum NoReach {
    #[error("the machine has no tip yet; learn it first")]
    NoTip,
    #[error("the tip cannot reach that place")]
    TooFar,
    #[error("the machine would touch something there")]
    Blocked,
}

/// The tip must come this near to its target, as a share of the arm's size.
const NEAR_ENOUGH: f64 = 0.01;

pub fn tip_goal(
    model: &Mechanism,
    checker: &ContactChecker,
    target: &Point3<f64>,
    present: &[f64],
) -> Result<Vec<f64>, NoReach> {
    let tip = find_tip(model).ok_or(NoReach::NoTip)?;
    let size = tip.place(model, present).ok_or(NoReach::NoTip)?;
    let free = |pose: &[f64]| checker.is_free(pose);
    let reached = reach_point_where(model, &tip, target, present, free).ok_or(NoReach::NoTip)?;
    if reached.miss > NEAR_ENOUGH * size.coords.norm() {
        return Err(NoReach::TooFar);
    }
    if !checker.is_free(&reached.positions) {
        return Err(NoReach::Blocked);
    }
    Ok(reached.positions)
}
