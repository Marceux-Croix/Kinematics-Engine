//! The hard limits. They are the same for every request, whoever asks.

use std::time::Duration;

#[derive(Clone, Copy, Debug)]
pub struct Limits {
    /// Radians per second.
    pub speed: f64,
    /// Fraction of rated torque while moving.
    pub torque: f64,
    /// Fraction of rated torque while stopped. It must carry the arm's weight.
    pub holding_torque: f64,
    /// Load that means the arm has hit something.
    pub overload: f64,
    /// Fraction of rated torque while a person moves the arm by hand. It must carry
    /// the arm's weight, and a person must be able to overcome it.
    pub guiding_torque: f64,
    /// Fastest that a hand may move a motor, in radians per second. Faster means
    /// that the arm falls or was pushed hard.
    pub guiding_speed: f64,
    /// Farthest goal from where the motor is now, in radians.
    pub step: f64,
    pub temperature_celsius: f64,
    /// Longest silence of the core while the arm moves.
    pub silence: Duration,
}

impl Default for Limits {
    fn default() -> Self {
        Self {
            speed: 1.0,
            torque: 0.8,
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
