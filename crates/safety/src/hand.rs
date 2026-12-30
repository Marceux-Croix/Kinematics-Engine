//! Makes one motor follow a hand while guiding. The motor holds its place with low torque. When
//! something moves it farther than its own weight does, the goal moves along, so the motor holds
//! the new place.

/// Movement beyond the sag, in radians, that counts as a push by a hand.
const GIVE: f64 = 0.015;
/// Control cycles for the arm to sink into the lower torque before its sag is measured.
const SETTLE_CYCLES: u32 = 15;

/// The following state of one motor.
#[derive(Default)]
pub(crate) struct Hand {
    /// Where the motor is told to be, in radians.
    goal: f64,
    /// How far the arm's weight pushes the motor from its goal, in radians, signed.
    sag: f64,
    /// Control cycles since guiding began.
    cycles: u32,
}

impl Hand {
    /// Starts to follow a motor that stands at `position`, in radians.
    pub fn at(position: f64) -> Self {
        Self {
            goal: position,
            ..Self::default()
        }
    }

    /// Takes the position of this cycle, in radians. Returns a new goal when a hand has moved the
    /// motor, and `None` otherwise, also during the first cycles while it sinks.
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
