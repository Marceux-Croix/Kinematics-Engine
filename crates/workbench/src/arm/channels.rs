//! The outputs and inputs of the machine, as the workbench reports them.

use device::{DeviceError, InputBus, InputInfo, OutputBus, OutputInfo, Reading};
use protocol::OutputValue;
use safety::GuardedBus;

pub struct Channels {
    pub outputs: Vec<OutputInfo>,
    pub inputs: Vec<InputInfo>,
}

impl Channels {
    pub fn of(bus: &mut GuardedBus) -> Result<Self, DeviceError> {
        Ok(Self {
            outputs: bus.outputs()?,
            inputs: bus.inputs()?,
        })
    }

    pub fn values(&self, bus: &GuardedBus) -> Vec<OutputValue> {
        let values = bus.output_values().into_iter();
        values
            .map(|(id, value)| OutputValue { id, value })
            .collect()
    }

    /// An input that gave no reading yet is left out.
    pub fn readings(&self, bus: &mut GuardedBus) -> Vec<Reading> {
        let inputs = self.inputs.iter();
        inputs
            .filter_map(|input| bus.read_input(&input.id).ok())
            .collect()
    }
}
