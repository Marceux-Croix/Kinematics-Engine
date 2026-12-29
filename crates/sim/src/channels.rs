//! A simulated emitter and sensor: a small heater and the thermometer on its block.

use crate::Clock;
use device::{DeviceError, InputBus, InputInfo, OutputBus, OutputInfo, Reading};
use std::{
    sync::{Arc, Mutex, MutexGuard},
    time::Duration,
};

pub const HEATER: &str = "heater";
pub const THERMOMETER: &str = "thermometer";

const ROOM: f64 = 22.0;
/// Rise above the room at full power, in degrees.
const RISE: f64 = 30.0;
/// Seconds in which the block closes about two thirds of the gap to its end value.
const SLOWNESS: f64 = 8.0;

struct State {
    power: f64,
    celsius: f64,
    at: Duration,
}

/// Clones share one heater.
#[derive(Clone)]
pub struct SimChannels {
    clock: Clock,
    state: Arc<Mutex<State>>,
}

impl SimChannels {
    pub fn new(clock: Clock) -> Self {
        let state = State {
            power: 0.0,
            celsius: ROOM,
            at: clock.now(),
        };
        Self {
            clock,
            state: Arc::new(Mutex::new(state)),
        }
    }

    /// Simulates up to the present time of the clock.
    fn advance(&self) -> MutexGuard<'_, State> {
        let mut state = self.state.lock().expect("simulation state");
        let now = self.clock.now();
        let passed = now.saturating_sub(state.at).as_secs_f64();
        let goal = ROOM + RISE * state.power;
        state.celsius = goal + (state.celsius - goal) * (-passed / SLOWNESS).exp();
        state.at = now;
        state
    }
}

impl OutputBus for SimChannels {
    fn outputs(&mut self) -> Result<Vec<OutputInfo>, DeviceError> {
        Ok(vec![OutputInfo {
            id: HEATER.into(),
            quantity: "heat".into(),
            unit: "fraction".into(),
            range: [0.0, 1.0],
            safe: 0.0,
            rate: 20.0,
            delay: 0.05,
        }])
    }

    fn set_output(&mut self, id: &str, value: f64) -> Result<(), DeviceError> {
        if id != HEATER {
            return Err(DeviceError::UnknownChannel(id.into()));
        }
        if !value.is_finite() {
            return Err(DeviceError::InvalidValue(id.into()));
        }
        self.advance().power = value.clamp(0.0, 1.0);
        Ok(())
    }
}

impl InputBus for SimChannels {
    fn inputs(&mut self) -> Result<Vec<InputInfo>, DeviceError> {
        Ok(vec![InputInfo {
            id: THERMOMETER.into(),
            quantity: "temperature".into(),
            unit: "celsius".into(),
            range: [-10.0, 60.0],
            rate: 10.0,
            delay: 0.1,
        }])
    }

    fn read_input(&mut self, id: &str) -> Result<Reading, DeviceError> {
        if id != THERMOMETER {
            return Err(DeviceError::UnknownChannel(id.into()));
        }
        let state = self.advance();
        Ok(Reading {
            id: id.into(),
            time: state.at,
            value: Some(state.celsius),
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
        assert!(early > ROOM && early < ROOM + 10.0, "{early}");
        assert!((after(100) - ROOM - RISE).abs() < 0.1);
    }
}
