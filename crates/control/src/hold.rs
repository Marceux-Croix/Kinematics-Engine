//! Lets joints go straight to where the user drags them, and stops them before
//! contact.

use motion::ContactChecker;

/// The arm looks this far ahead, in radians. It is more than the way that a joint
/// needs to stop.
const AHEAD: f64 = 0.12;

/// Whether the arm may go on toward `goals`. An arm that is already too near to
/// something may only move away from it.
pub fn may_go_on(checker: &ContactChecker, present: &[f64], goals: &[f64]) -> bool {
    let ahead: Vec<f64> = present
        .iter()
        .zip(goals)
        .map(|(here, goal)| here + (goal - here).clamp(-AHEAD, AHEAD))
        .collect();
    let free = checker.free_distance(&ahead);
    free > 0.0 || free > checker.free_distance(present) + 1e-6
}
