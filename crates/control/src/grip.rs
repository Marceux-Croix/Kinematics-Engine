//! Closes or opens the gripper until it arrives or holds something.

/// The goal runs this far ahead of the motor, in radians. All numbers here are motor
/// radians. The safety process takes
/// a larger distance for a blocked motor.
const LEAD: f64 = 0.04;
const PROGRESS: f64 = 0.002;
/// Cycles without progress that mean that the gripper holds something.
const HELD_CYCLES: u32 = 15;

#[derive(Clone, Debug)]
pub struct Grip {
    position: f64,
    farthest: Option<f64>,
    still: u32,
}

impl Grip {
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
