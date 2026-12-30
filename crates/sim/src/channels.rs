//! Simulated emitters and sensors. Each sensor moves slowly toward a value that
//! the outputs set. The plain test arm has a small heater with a thermometer on its
//! block.

use crate::Clock;
use device::{DeviceError, InputBus, InputInfo, OutputBus, OutputInfo, Reading};
use std::{
    sync::{Arc, Mutex, MutexGuard},
    time::Duration,
};

pub const HEATER: &str = "heater";
pub const THERMOMETER: &str = "thermometer";

/// The outputs and sensors of a simulated machine.
#[derive(Clone, Debug, PartialEq)]
pub struct ChannelDesign {
    pub outputs: Vec<OutputInfo>,
    pub inputs: Vec<SensorDesign>,
}

/// A sensor whose reading closes about two thirds of the gap to its end value in
/// `slowness` seconds.
#[derive(Clone, Debug, PartialEq)]
pub struct SensorDesign {
    pub info: InputInfo,
    /// Its value when every output is at zero.
    pub rest: f64,
    /// What one unit of each output adds in the end, in the order of the outputs.
    pub gains: Vec<f64>,
    pub slowness: f64,
}

impl ChannelDesign {
    /// No outputs and no sensors.
    pub fn none() -> Self {
        Self {
            outputs: vec![],
            inputs: vec![],
        }
    }

    /// The heater and its thermometer.
    pub fn bench() -> Self {
        Self {
            outputs: vec![OutputInfo {
                id: HEATER.into(),
                quantity: "heat".into(),
                unit: "fraction".into(),
                range: [0.0, 1.0],
                safe: 0.0,
                rate: 20.0,
                delay: 0.05,
            }],
            inputs: vec![SensorDesign {
                info: InputInfo {
                    id: THERMOMETER.into(),
                    quantity: "temperature".into(),
                    unit: "celsius".into(),
                    range: [-10.0, 60.0],
                    rate: 10.0,
                    delay: 0.1,
                },
                rest: 22.0,
                gains: vec![30.0],
                slowness: 8.0,
            }],
        }
    }
}

/// The changing values of the devices.
struct State {
    set: Vec<f64>,
    values: Vec<f64>,
    at: Duration,
}

/// The simulated outputs and sensors. Clones share the same devices.
#[derive(Clone)]
pub struct SimChannels {
    design: Arc<ChannelDesign>,
    clock: Clock,
    state: Arc<Mutex<State>>,
}

impl SimChannels {
    /// The heater and its thermometer.
    pub fn new(clock: Clock) -> Self {
        Self::of(ChannelDesign::bench(), clock)
    }

    /// Makes the devices of `design`, with every output at its safe value and every sensor
    /// at rest.
    pub fn of(design: ChannelDesign, clock: Clock) -> Self {
        let state = State {
            set: design.outputs.iter().map(|output| output.safe).collect(),
            values: design.inputs.iter().map(|input| input.rest).collect(),
            at: clock.now(),
        };
        Self {
            design: Arc::new(design),
            clock,
            state: Arc::new(Mutex::new(state)),
        }
    }

    /// Simulates up to the present time of the clock.
    fn advance(&self) -> MutexGuard<'_, State> {
        let mut state = self.state.lock().expect("simulation state");
        let State { set, values, at } = &mut *state;
        let now = self.clock.now();
        let passed = now.saturating_sub(*at).as_secs_f64();
        for (value, sensor) in values.iter_mut().zip(&self.design.inputs) {
            let effects = sensor.gains.iter().zip(set.iter());
            let goal = sensor.rest + effects.map(|(gain, set)| gain * set).sum::<f64>();
            *value = goal + (*value - goal) * (-passed / sensor.slowness).exp();
        }
        *at = now;
        state
    }
}

impl OutputBus for SimChannels {
    fn outputs(&mut self) -> Result<Vec<OutputInfo>, DeviceError> {
        Ok(self.design.outputs.clone())
    }

    fn set_output(&mut self, id: &str, value: f64) -> Result<(), DeviceError> {
        let index = self.design.outputs.iter().position(|o| o.id == id);
        let index = index.ok_or_else(|| DeviceError::UnknownChannel(id.into()))?;
        if !value.is_finite() {
            return Err(DeviceError::InvalidValue(id.into()));
        }
        let [low, high] = self.design.outputs[index].range;
        self.advance().set[index] = value.clamp(low, high);
        Ok(())
    }
}

impl InputBus for SimChannels {
    fn inputs(&mut self) -> Result<Vec<InputInfo>, DeviceError> {
        let inputs = self.design.inputs.iter();
        Ok(inputs.map(|sensor| sensor.info.clone()).collect())
    }

    fn read_input(&mut self, id: &str) -> Result<Reading, DeviceError> {
        let index = self.design.inputs.iter().position(|s| s.info.id == id);
        let index = index.ok_or_else(|| DeviceError::UnknownChannel(id.into()))?;
        let state = self.advance();
        Ok(Reading {
            id: id.into(),
            time: state.at,
            value: Some(state.values[index]),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use device::conformance::{check_input_bus, check_output_bus};

    #[test]
    fn the_channels_pass_the_shared_checks() {
        let clock = Clock::manual();
        let mut channels = SimChannels::new(clock.clone());
        check_output_bus(&mut channels, |time| clock.wait(time));
        check_input_bus(&mut channels, |time| clock.wait(time));
    }

    #[test]
    fn the_thermometer_follows_the_heater_slowly() {
        let clock = Clock::manual();
        let mut channels = SimChannels::new(clock.clone());
        channels.set_output(HEATER, 1.0).unwrap();
        let mut after = |seconds| {
            clock.wait(Duration::from_secs(seconds));
            channels.read_input(THERMOMETER).unwrap().value.unwrap()
        };
        let early = after(1);
        assert!(early > 22.0 && early < 32.0, "{early}");
        assert!((after(100) - 52.0).abs() < 0.1);
    }
}
