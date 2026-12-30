//! Looks ahead before the joints move toward where the user wants them, and stops them before
//! contact.

use motion::ContactChecker;

/// The arm looks this far ahead, in motor radians. It is more than the way that a joint needs to
/// stop.
const AHEAD: f64 = 0.12;

/// Returns whether the arm may go on toward `goals`. An arm that is already too near to something
/// may only move away from it. `per_joint` is the motor movement for each joint unit.
pub fn may_go_on(
    checker: &ContactChecker,
    per_joint: &[f64],
    present: &[f64],
    goals: &[f64],
) -> bool {
    let ahead: Vec<f64> = present
        .iter()
        .zip(goals)
        .zip(per_joint)
        .map(|((here, goal), per)| here + ((goal - here) * per).clamp(-AHEAD, AHEAD) / per)
        .collect();
    let free = checker.free_distance(&ahead);
    free > 0.0 || free > checker.free_distance(present) + 1e-6
}
