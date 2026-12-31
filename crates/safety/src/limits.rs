//! The hard limits. They are the same for every request, whoever asks.
//!
//! "Stops" below means: every output goes to rest, every motor holds where it is with
//! `holding_torque`, and nothing moves until a person confirms again that the area is clear. A
//! fault in a motor or input reading must be seen in 2 control cycles (20 ms each) or readings in a
//! row before it stops the machine.

use device::MotorInfo;
use std::time::Duration;

/// The limits that `Guard` applies. The `Default` values were set for the simulated arms, and
/// `real_motors` gives those for motors on USB.
#[derive(Clone, Copy, Debug)]
pub struct Limits {
    /// Highest speed cap of a motor, in radians per second. A higher request, or a higher motor top
    /// speed, is cut to it. The motor itself holds this cap.
    pub speed: f64,
    /// Highest torque cap while moving, as a fraction of rated torque. A higher request is cut to
    /// it.
    pub torque: f64,
    /// Highest speed cap of a motor that only counts its steps, in radians per second. Nothing in the
    /// machine notices when such a motor is blocked or slips, so it must do less harm.
    pub counted_speed: f64,
    /// Highest torque cap while moving of a motor that only counts its steps, as a fraction of rated
    /// torque. It has no effect on a motor whose current is set by hand on its driver board.
    pub counted_torque: f64,
    /// Torque cap of a stopped motor, as a fraction of rated torque. It must carry the arm's
    /// weight.
    pub holding_torque: f64,
    /// Load (fraction of rated torque, either direction) that means that the arm has hit something.
    /// A motor that reads more stops the machine.
    pub overload: f64,
    /// Torque cap while a person moves the arm by hand, as a fraction of rated torque. It must
    /// carry the arm's weight, and a person must be able to overcome it.
    pub guiding_torque: f64,
    /// Fastest that a hand may move a motor, in radians per second. A faster reading while guiding
    /// means that the arm falls or was pushed hard, and stops the machine.
    pub guiding_speed: f64,
    /// Farthest that a goal may lie from where the motor is now, in radians. A goal farther away is
    /// cut to this distance. Nothing stops.
    pub step: f64,
    /// Highest temperature of a motor, in degrees Celsius. A hotter motor stops the machine.
    pub temperature_celsius: f64,
    /// Longest time without a request from the core while a motor moves or an output is away from
    /// rest. After a longer silence the machine stops at once.
    pub silence: Duration,
}

impl Default for Limits {
    fn default() -> Self {
        Self {
            speed: 1.0,
            torque: 0.8,
            counted_speed: 0.3,
            counted_torque: 0.5,
            holding_torque: 0.6,
            overload: 0.7,
            guiding_torque: 0.4,
            guiding_speed: 1.6,
            step: 0.6,
            temperature_celsius: 60.0,
            silence: Duration::from_millis(100),
        }
    }
}

impl Limits {
    /// The limits for real motors: half the speed of the simulated ones, so that a person has time
    /// to press Stop. The torque limits are the same, because learning pushes against the ends of
    /// the travel and must stay below the overload.
    pub fn real_motors() -> Self {
        Self {
            speed: 0.5,
            ..Self::default()
        }
    }

    /// Returns the highest speed cap (radians per second) and torque cap (fraction of rated torque)
    /// of this motor.
    pub(crate) fn most(&self, motor: &MotorInfo) -> (f64, f64) {
        let speed = self.speed.min(motor.max_speed);
        if motor.counts_position {
            let torque = self.torque.min(self.counted_torque);
            (speed.min(self.counted_speed), torque)
        } else {
            (speed, self.torque)
        }
    }
}
