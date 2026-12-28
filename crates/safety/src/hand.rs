//! Makes one motor follow a hand. The motor holds its place until something
//! pushes it away by more than its own weight does, and then holds the new place.

/// Push that counts as a hand, in radians.
const GIVE: f64 = 0.015;
/// Time for the arm to sink into the lower torque before its rest is measured.
const SETTLE_CYCLES: u32 = 15;

#[derive(Default)]
pub(crate) struct Hand {
    goal: f64,
    /// How far the arm's weight pushes the motor from its goal.
    sag: f64,
    cycles: u32,
}

impl Hand {
    pub fn at(position: f64) -> Self {
        Self {
            goal: position,
            ..Self::default()
        }
    }

    /// The new goal, when a hand has moved the motor to `position`.
    pub fn follow(&mut self, position: f64) -> Option<f64> {
        self.cycles = self.cycles.saturating_add(1);
        if self.cycles <= SETTLE_CYCLES {
            self.sag = position - self.goal;
            return None;
        }
        let push = position - self.goal - self.sag;
        if push.abs() < GIVE {
            return None;
        }
        self.goal = position - self.sag;
        Some(self.goal)
    }
}
