//! The motor interface.
//!
//! Angles are in radians at the motor output (the shaft that leaves the motor's own gearbox).
//! Torque is the turning force of a motor, given here as a fraction of its rated torque (the torque
//! that the motor is built to give).

use crate::DeviceError;
use serde::{Deserialize, Serialize};
use std::{fmt, time::Duration};

/// The address of one motor. Only the backend gives it a meaning.
#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(transparent)]
pub struct MotorId(pub String);

impl fmt::Display for MotorId {
    fn fmt(&self, formatter: &mut fmt::Formatter) -> fmt::Result {
        formatter.write_str(&self.0)
    }
}

/// What a motor says about itself. These facts do not change.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MotorInfo {
    /// Address that the `MotorBus` methods take. Each motor has its own.
    pub id: MotorId,
    /// Name of the motor type, in the words of the device.
    pub model: String,
    /// Lowest and highest goal that the motor takes, in radians. The first is below the second. The
    /// machine around the motor may allow less.
    pub range: [f64; 2],
    /// Top speed in radians per second. More than 0.
    pub max_speed: f64,
    /// Whether `MotorState::position` is given. The safety process stops the machine when a motor
    /// that says so gives no position, and it cannot move a motor that gives none.
    pub reports_position: bool,
    /// Whether `MotorState::position` is counted from the steps that were sent and not measured, as
    /// for an open-loop stepper. The motor can stand still or slip while the count goes on, so only
    /// a camera shows whether it moved.
    pub counts_position: bool,
    /// Whether `MotorState::load` is given.
    pub reports_load: bool,
}

/// The readings of one motor at one time.
///
/// A `None` turns off the safety checks that need that value.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MotorState {
    /// The motor that was read.
    pub id: MotorId,
    /// Time since the backend started. It never goes backward.
    pub time: Duration,
    /// Angle in radians.
    pub position: Option<f64>,
    /// Speed in radians per second, signed. Without it, the safety process calculates the speed
    /// from the positions.
    pub velocity: Option<f64>,
    /// Torque that the motor gives now, as a fraction of its rated torque, signed.
    pub load: Option<f64>,
    /// Temperature of the motor in degrees Celsius.
    pub temperature_celsius: Option<f64>,
    /// Electrical power that the motor or its driver takes now, in watts. It counts the heat in
    /// the windings and the work on the load. It is negative when the motor gives power back.
    /// `None` when the device cannot measure it. No safety check needs it. The program uses it to
    /// find how the weight is spread over the parts.
    pub power_watts: Option<f64>,
}

/// All the motors of a machine.
///
/// An implementation must:
///
/// - have the torque on when it is ready, because the safety process never calls `set_torque`,
/// - keep each motor within the caps of `set_caps`,
/// - move a motor to its goal and hold it there.
///
/// `conformance::check_motor_bus` checks the calls, the speed cap and that goals are reached. Only
/// the safety process may open a backend that moves real motors.
pub trait MotorBus: Send {
    /// Finds every motor and returns its facts. The user supplies no addresses. A second call gives
    /// the same list.
    ///
    /// Fails with `DeviceError::Lost` when the motors cannot be reached.
    fn scan(&mut self) -> Result<Vec<MotorInfo>, DeviceError>;

    /// Returns the newest readings of one motor.
    ///
    /// Fails with `DeviceError::UnknownMotor`, or with `DeviceError::Lost` when the motor does not
    /// answer.
    fn read(&mut self, id: &MotorId) -> Result<MotorState, DeviceError>;

    /// Sets the position, in radians, that the motor moves toward. The call does not wait for the
    /// motor to arrive. A goal outside `MotorInfo::range` is clamped to the range.
    ///
    /// Fails with `DeviceError::InvalidGoal` for a position that is not a finite number,
    /// `DeviceError::UnknownMotor`, or `DeviceError::Lost`.
    fn set_goal(&mut self, id: &MotorId, position: f64) -> Result<(), DeviceError>;

    /// Limits the speed (radians per second) and the torque (fraction of rated torque) of one
    /// motor, until the next call.
    ///
    /// Fails with `DeviceError::UnknownMotor` or `DeviceError::Lost`.
    fn set_caps(&mut self, id: &MotorId, speed: f64, torque: f64) -> Result<(), DeviceError>;

    /// Stops every motion at once, where the device has a command for that. The motors go on holding.
    /// The safety process calls it first in a stop, and then sets each goal to the place where the
    /// motor is. It returns nothing, because the stop goes on whatever happens.
    fn halt(&mut self) {}

    /// Turns the torque of one motor on or off. A motor with its torque off does not hold its place
    /// and can be moved by hand.
    ///
    /// Fails with `DeviceError::UnknownMotor` or `DeviceError::Lost`.
    fn set_torque(&mut self, id: &MotorId, on: bool) -> Result<(), DeviceError>;
}
