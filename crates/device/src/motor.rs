//! The motor interface.

use crate::DeviceError;
use serde::{Deserialize, Serialize};
use std::{fmt, time::Duration};

/// An address that only the backend understands.
#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(transparent)]
pub struct MotorId(pub String);

impl fmt::Display for MotorId {
    fn fmt(&self, formatter: &mut fmt::Formatter) -> fmt::Result {
        formatter.write_str(&self.0)
    }
}

/// What a motor says about itself. Angles are in radians at the motor output.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MotorInfo {
    pub id: MotorId,
    pub model: String,
    pub range: [f64; 2],
    pub max_speed: f64,
    pub reports_position: bool,
    pub reports_load: bool,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MotorState {
    pub id: MotorId,
    /// Time since the backend started.
    pub time: Duration,
    pub position: Option<f64>,
    pub velocity: Option<f64>,
    /// Fraction of the motor's rated torque, signed.
    pub load: Option<f64>,
    pub temperature_celsius: Option<f64>,
}

pub trait MotorBus: Send {
    /// Finds every motor. The user supplies no addresses.
    fn scan(&mut self) -> Result<Vec<MotorInfo>, DeviceError>;

    fn read(&mut self, id: &MotorId) -> Result<MotorState, DeviceError>;

    /// Sets the position that the motor moves toward. A goal outside the motor's
    /// range is clamped to the range.
    fn set_goal(&mut self, id: &MotorId, position: f64) -> Result<(), DeviceError>;

    /// Caps speed (radians per second) and torque (fraction of rated torque).
    fn set_caps(&mut self, id: &MotorId, speed: f64, torque: f64) -> Result<(), DeviceError>;

    /// Turns torque on or off. A motor with torque off can be moved by hand.
    fn set_torque(&mut self, id: &MotorId, on: bool) -> Result<(), DeviceError>;
}
