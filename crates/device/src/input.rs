//! The input interface: any sensor that the machine already has, besides a camera, such as
//! pressure, temperature, a switch or force.

use crate::DeviceError;
use serde::{Deserialize, Serialize};
use std::time::Duration;

/// What an input says about itself. All of it is a fact of the device.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct InputInfo {
    /// Address that `InputBus::read_input` takes. Each input has its own.
    pub id: String,
    /// What it measures, in the words of the device, for example "temperature".
    pub quantity: String,
    /// Unit of `range` and of the readings, in the words of the device. Not empty.
    pub unit: String,
    /// Lowest and highest value that are safe to read, in `unit`. The safety process stops the
    /// machine when readings stay outside them.
    pub range: [f64; 2],
    /// Most new readings for each second. More than 0.
    pub rate: f64,
    /// Seconds from a change in the world until a reading shows it. 0 or more.
    pub delay: f64,
}

/// One value of one input at one time.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Reading {
    /// The `InputInfo::id` of the input.
    pub id: String,
    /// Time since the backend started.
    pub time: Duration,
    /// The value in the unit of the input. `None` when the sensor gives no value, which the safety
    /// process treats as a fault.
    pub value: Option<f64>,
}

/// All the sensors of a machine.
///
/// An implementation must give the same list each time, with facts that make sense (a non-empty
/// range, a rate above 0, a delay of 0 or more), and reading times that advance.
/// `conformance::check_input_bus` checks this.
pub trait InputBus: Send {
    /// Lists every input and its facts. Fails with `DeviceError::Lost` when the device cannot be
    /// reached.
    fn inputs(&mut self) -> Result<Vec<InputInfo>, DeviceError>;

    /// Returns the newest reading of the input `id`.
    ///
    /// Fails with `DeviceError::UnknownChannel` for an id that is not in the list, and with
    /// `DeviceError::Lost` when the device cannot be reached.
    fn read_input(&mut self, id: &str) -> Result<Reading, DeviceError>;
}
