//! A driver: it talks to devices. This one has a motor, an output and an input that
//! exist only in memory. Put the commands of your devices in their place.
//!
//! The safety process is the only caller. Its values are already limited, and it
//! needs an answer within 100 ms.

use device::{
    DeviceError, InputBus, InputInfo, MotorBus, MotorId, MotorInfo, MotorState, OutputBus,
    OutputInfo, Reading,
};
use plugins::serve_driver;
use std::{io, time::Duration};

/// The state of the pretend devices: one motor, one lamp and one light sensor.
#[derive(Default)]
struct Devices {
    position: f64,
    lamp: f64,
    reads: u64,
}

/// Refuses a motor other than "1", the only one here.
fn known(id: &MotorId) -> Result<(), DeviceError> {
    (id.0 == "1")
        .then_some(())
        .ok_or_else(|| DeviceError::UnknownMotor(id.0.clone()))
}

impl MotorBus for Devices {
    fn scan(&mut self) -> Result<Vec<MotorInfo>, DeviceError> {
        Ok(vec![MotorInfo {
            id: MotorId("1".into()),
            model: "example".into(),
            range: [-1.0, 1.0],
            max_speed: 1.0,
            reports_position: true,
            counts_position: false,
            reports_load: false,
        }])
    }

    fn read(&mut self, id: &MotorId) -> Result<MotorState, DeviceError> {
        known(id)?;
        self.reads += 1;
        Ok(MotorState {
            id: id.clone(),
            time: Duration::from_millis(self.reads),
            position: Some(self.position),
            velocity: Some(0.0),
            load: None,
            temperature_celsius: None,
            power_watts: None,
        })
    }

    fn set_goal(&mut self, id: &MotorId, position: f64) -> Result<(), DeviceError> {
        known(id)?;
        self.position = position.clamp(-1.0, 1.0);
        Ok(())
    }

    fn set_caps(&mut self, id: &MotorId, _speed: f64, _torque: f64) -> Result<(), DeviceError> {
        known(id)
    }

    fn set_torque(&mut self, id: &MotorId, _on: bool) -> Result<(), DeviceError> {
        known(id)
    }
}

impl OutputBus for Devices {
    fn outputs(&mut self) -> Result<Vec<OutputInfo>, DeviceError> {
        Ok(vec![OutputInfo {
            id: "out1".into(),
            quantity: "light".into(),
            unit: "fraction".into(),
            range: [0.0, 1.0],
            safe: 0.0,
            rate: 10.0,
            delay: 0.0,
        }])
    }

    fn set_output(&mut self, id: &str, value: f64) -> Result<(), DeviceError> {
        if id != "out1" {
            return Err(DeviceError::UnknownChannel(id.into()));
        }
        self.lamp = value.clamp(0.0, 1.0);
        Ok(())
    }
}

impl InputBus for Devices {
    fn inputs(&mut self) -> Result<Vec<InputInfo>, DeviceError> {
        Ok(vec![InputInfo {
            id: "in1".into(),
            quantity: "light".into(),
            unit: "fraction".into(),
            range: [0.0, 1.0],
            rate: 10.0,
            delay: 0.0,
        }])
    }

    fn read_input(&mut self, id: &str) -> Result<Reading, DeviceError> {
        if id != "in1" {
            return Err(DeviceError::UnknownChannel(id.into()));
        }
        self.reads += 1;
        Ok(Reading {
            id: id.into(),
            time: Duration::from_millis(self.reads),
            value: Some(self.lamp),
        })
    }
}

fn main() -> io::Result<()> {
    serve_driver(
        &mut Devices::default(),
        io::stdin().lock(),
        io::stdout().lock(),
    )
}
