//! What the program needs from one motor protocol. A new protocol implements `Protocol` and gets a
//! line in `identify`. The rules that keep the motors safe are in `Chain`, once for all protocols.

use crate::link::LinkError;
use std::time::Duration;

/// Goals of motors that can turn without an end are kept within this many turns.
pub const FREE_TURNS: f64 = 256.0;

/// What is known about one motor before it moves. Angles are in radians at the motor output.
#[derive(Clone, Debug, PartialEq)]
pub struct Facts {
    /// Address on this port, as text.
    pub address: String,
    pub model: String,
    /// Lowest and highest goal.
    pub range: [f64; 2],
    /// Top speed in radians per second.
    pub max_speed: f64,
    /// Lowest speed cap in radians per second that the motor itself keeps. For a lower cap, `Chain`
    /// moves the goal in small steps. Infinite for a motor that has no speed cap.
    pub slowest_cap: f64,
    /// The position is counted from the steps that were sent.
    pub counts_position: bool,
    pub reports_load: bool,
    /// The motor still knows its position after its power was off. One that counts turns does not.
    pub keeps_zero: bool,
}

/// What one motor said about itself just now. The units are those of `device::MotorState`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Reading {
    /// When it was measured, on the clock of the link.
    pub time: Duration,
    pub position: f64,
    pub velocity: Option<f64>,
    pub load: Option<f64>,
    pub temperature_celsius: Option<f64>,
    pub power_watts: Option<f64>,
}

/// The answer of one motor to a request for its state.
#[derive(Clone, Debug, PartialEq)]
pub enum Answer {
    Good(Reading),
    /// Nothing usable arrived.
    Missing,
    /// The motor says that it has a fault. Holds the reason for the user.
    Fault(String),
}

/// The caps of one motor and the goal that they apply to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Caps {
    /// Radians per second. More than 0.
    pub speed: f64,
    /// Fraction of rated torque, 0 to 1.
    pub torque: f64,
    /// The goal in use, in radians, for motors that take a new cap only together with a goal.
    pub goal: f64,
}

/// The motors on one link, all of one protocol. Motors are named by their place in `facts`.
///
/// No method may write permanent memory. An `Err` means that the whole link is gone.
pub trait Protocol: Send {
    /// The motors, in the order of their addresses. It never changes.
    fn facts(&self) -> &[Facts];

    /// The time now on the clock of the link.
    fn now(&self) -> Duration;

    /// Reads the state of the given motors. Gives one answer for each, in the same order, in
    /// bounded time.
    fn read(&mut self, motors: &[usize]) -> Result<Vec<Answer>, LinkError>;

    /// Sends goals in radians, all at once where the protocol can. Does not wait for the motion.
    fn send_goals(&mut self, goals: &[(usize, f64)]) -> Result<(), LinkError>;

    /// Sets the caps of one motor. Returns whether the motor confirmed them.
    fn set_caps(&mut self, motor: usize, caps: Caps) -> Result<bool, LinkError>;

    /// Turns the torque of one motor on or off. Returns whether the motor confirmed it.
    fn set_torque(&mut self, motor: usize, on: bool) -> Result<bool, LinkError>;

    /// Stops every motion at once and holds, where the device has a command for that. Returns whether
    /// it has one. The motors then stand where the next reading says, and not at the last goal.
    fn halt(&mut self) -> Result<bool, LinkError> {
        Ok(false)
    }

    /// Returns whether the torque of one motor is on, or `None` when it does not answer.
    fn torque(&mut self, motor: usize) -> Result<Option<bool>, LinkError>;
}
