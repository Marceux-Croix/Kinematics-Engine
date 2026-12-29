//! The input interface: any sensor that the machine already has, besides a camera,
//! such as pressure, temperature, a switch or force.

use crate::DeviceError;
use serde::{Deserialize, Serialize};
use std::time::Duration;

/// What an input says about itself. All of it is a fact of the device.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct InputInfo {
    pub id: String,
    /// What it measures, in the words of the device, for example "temperature".
    pub quantity: String,
    pub unit: String,
    /// The values that are safe to read, in `unit`. A reading outside them stops the
    /// machine.
    pub range: [f64; 2],
    /// Most new readings for each second.
    pub rate: f64,
    /// Seconds from a change in the world until a reading shows it.
    pub delay: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Reading {
    pub id: String,
    /// Time since the backend started.
    pub time: Duration,
    /// `None` when the sensor gives no value.
    pub value: Option<f64>,
}

pub trait InputBus: Send {
    fn inputs(&mut self) -> Result<Vec<InputInfo>, DeviceError>;

    fn read_input(&mut self, id: &str) -> Result<Reading, DeviceError>;
}
