//! The output interface: anything besides a motor that the program can set, such as
//! a pump, a valve, a heater or a lamp.

use crate::DeviceError;
use serde::{Deserialize, Serialize};

/// What an output says about itself. All of it is a fact of the device.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct OutputInfo {
    pub id: String,
    /// What it acts on, in the words of the device, for example "heat".
    pub quantity: String,
    pub unit: String,
    /// The values that are safe to set, in `unit`.
    pub range: [f64; 2],
    /// The value at rest. A stop and a lost program set it.
    pub safe: f64,
    /// Most settings for each second.
    pub rate: f64,
    /// Seconds from a setting until the device acts on it.
    pub delay: f64,
}

pub trait OutputBus: Send {
    fn outputs(&mut self) -> Result<Vec<OutputInfo>, DeviceError>;

    /// A value outside the range of the output is clamped to the range.
    fn set_output(&mut self, id: &str, value: f64) -> Result<(), DeviceError>;
}
