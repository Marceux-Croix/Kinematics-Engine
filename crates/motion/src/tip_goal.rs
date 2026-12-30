//! Joint positions for the targets of one tip or several, free of contact.

use crate::{ContactChecker, find_tip, find_tips, reach_point_where, reach_points};
use mechanism::Mechanism;
use nalgebra::Point3;
use thiserror::Error;

/// Why no joint positions were found for a target.
#[derive(Clone, Copy, Debug, Error, PartialEq, Eq)]
pub enum NoReach {
    #[error("the machine has no tip yet; learn it first")]
    NoTip,
    #[error("the tip cannot reach that place")]
    TooFar,
    #[error("the machine would touch something there")]
    Blocked,
    #[error("the machine has no tip {}", .0 + 1)]
    NoSuchTip(usize),
    #[error("tip {} cannot reach that place", .0 + 1)]
    TipTooFar(usize),
}

/// The tip must come this near to its target, as a share of the arm's size.
const NEAR_ENOUGH: f64 = 0.01;

/// Returns joint positions that bring the tip of the machine to `target` without
/// contact at that pose. The way there is not checked here; see `find_path`.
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

/// Joint positions that bring several tips to their places at once. A target names a
/// tip by its number in `find_tips`. A machine with one tip is solved as `tip_goal`
/// does.
pub fn tip_goals(
    model: &Mechanism,
    checker: &ContactChecker,
    targets: &[(usize, Point3<f64>)],
    present: &[f64],
) -> Result<Vec<f64>, NoReach> {
    let tips = find_tips(model);
    let first = tips.first().ok_or(NoReach::NoTip)?;
    let wanted = targets
        .iter()
        .map(|&(number, place)| {
            let tip = tips.get(number).ok_or(NoReach::NoSuchTip(number))?;
            Ok((*tip, place))
        })
        .collect::<Result<Vec<_>, NoReach>>()?;
    if let ([_], [(_, target)]) = (&tips[..], &wanted[..]) {
        return tip_goal(model, checker, target, present);
    }
    if wanted.is_empty() {
        return Ok(present.to_vec());
    }
    let size = first.place(model, present).ok_or(NoReach::NoTip)?;
    let size = size.coords.norm();
    let free = |pose: &[f64]| checker.is_free(pose);
    let reached = reach_points(model, &wanted, present, FINE * size, free);
    let reached = reached.ok_or(NoReach::NoTip)?;
    let too_far = |miss: &f64| *miss > NEAR_ENOUGH * size;
    if let Some(at) = reached.misses.iter().position(too_far) {
        return Err(NoReach::TipTooFar(targets[at].0));
    }
    if !checker.is_free(&reached.positions) {
        return Err(NoReach::Blocked);
    }
    Ok(reached.positions)
}

/// How near the search tries to come, as a share of the size.
const FINE: f64 = 2e-4;
