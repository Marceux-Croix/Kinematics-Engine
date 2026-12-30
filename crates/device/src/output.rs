//! The output interface: anything besides a motor that the program can set, such as a pump, a
//! valve, a heater or a lamp.

use crate::DeviceError;
use serde::{Deserialize, Serialize};

/// What an output says about itself. All of it is a fact of the device.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct OutputInfo {
    /// Address that `OutputBus::set_output` takes. Each output has its own.
    pub id: String,
    /// What it acts on, in the words of the device, for example "heat".
    pub quantity: String,
    /// Unit of `range`, `safe` and the values, in the words of the device. Not empty.
    pub unit: String,
    /// Lowest and highest value that are safe to set, in `unit`.
    pub range: [f64; 2],
    /// The value at rest, inside `range`. The safety process sets it at its start, on a stop, for
    /// hand guiding, and when the main program is lost or ends.
    pub safe: f64,
    /// Most settings for each second. More than 0.
    pub rate: f64,
    /// Seconds from a setting until the device acts on it. 0 or more.
    pub delay: f64,
}

/// All the outputs of a machine.
///
/// An implementation must give the same list each time, with facts that make sense (a non-empty
/// range, `safe` inside it, a rate above 0, a delay of 0 or more). It must take the value at rest
/// at any time, also sooner than `rate` allows. `conformance::check_output_bus` checks the calls
/// and the facts.
pub trait OutputBus: Send {
    /// Lists every output and its facts. Fails with `DeviceError::Lost` when the device cannot be
    /// reached.
    fn outputs(&mut self) -> Result<Vec<OutputInfo>, DeviceError>;

    /// Sets the output `id` to `value`, in its unit. A value outside its range is clamped to the
    /// range.
    ///
    /// Fails with `DeviceError::UnknownChannel` for an id that is not in the list,
    /// `DeviceError::InvalidValue` for a value that is not a finite number, and `DeviceError::Lost`
    /// when the device cannot be reached.
    fn set_output(&mut self, id: &str, value: f64) -> Result<(), DeviceError>;
}
