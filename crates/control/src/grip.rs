//! Closes or opens the gripper (the part that holds things) until it arrives or holds something.

/// The goal runs this far ahead of the motor, in motor radians (as are all numbers here). The
/// safety process takes a larger distance for a blocked motor.
const LEAD: f64 = 0.04;
/// Smallest movement, in motor radians, that counts as progress.
const PROGRESS: f64 = 0.002;
/// Cycles without progress that mean that the gripper holds something.
const HELD_CYCLES: u32 = 15;

/// The state of one closing or opening.
#[derive(Clone, Debug)]
pub struct Grip {
    /// Where the gripper should end.
    position: f64,
    /// Smallest distance to `position` so far.
    farthest: Option<f64>,
    /// Cycles without progress.
    still: u32,
}

impl Grip {
    /// Starts to move the gripper to `position`, in motor radians.
    pub fn new(position: f64) -> Self {
        Self {
            position,
            farthest: None,
            still: 0,
        }
    }

    /// The next goal of the gripper joint, and whether it is done. Afterward the
    /// goal stays a little beyond the held object, which keeps the grip firm.
    pub fn next(&mut self, here: f64) -> (f64, bool) {
        let to_go = self.position - here;
        let goal = here + to_go.clamp(-LEAD, LEAD);
        let left = to_go.abs();
        if self.farthest.is_none_or(|least| left < least - PROGRESS) {
            self.farthest = Some(left);
            self.still = 0;
        } else {
            self.still += 1;
        }
        (goal, left < PROGRESS || self.still > HELD_CYCLES)
    }
}
