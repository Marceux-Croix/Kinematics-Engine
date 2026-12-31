//! Translates between the units of the count servos and the device interfaces.

use device::{
    DeviceError, InputBus, InputInfo, MotorBus, MotorId, MotorInfo, MotorState, OutputBus,
    OutputInfo, Reading,
};
use sim::{
    CountMotor, CountServoBus, SimChannels, ZERO_COUNT, centirpm, counts, radians, speed_radians,
};
use std::time::Duration;

/// The address of a motor is its bus and its node number, such as "can:0x141".
const BUS: &str = "can:";

pub struct CountDriver {
    servos: CountServoBus,
    /// The heater and the thermometer, which are on the same machine.
    channels: SimChannels,
}

impl CountDriver {
    pub fn new(servos: CountServoBus, channels: SimChannels) -> Self {
        Self { servos, channels }
    }

    fn find(&self, id: &MotorId) -> Result<CountMotor, DeviceError> {
        let node =
            id.0.strip_prefix(BUS)
                .and_then(|node| node.strip_prefix("0x"))
                .and_then(|node| u16::from_str_radix(node, 16).ok());
        let motor = self
            .servos
            .motors()
            .into_iter()
            .find(|motor| Some(motor.node) == node);
        motor.ok_or_else(|| DeviceError::UnknownMotor(id.0.clone()))
    }
}

fn address(node: u16) -> MotorId {
    MotorId(format!("{BUS}0x{node:x}"))
}

fn angle(count: i32) -> f64 {
    radians(f64::from(count - ZERO_COUNT))
}

fn silent(id: &MotorId) -> DeviceError {
    DeviceError::Lost(format!("motor {id} does not answer"))
}

impl MotorBus for CountDriver {
    fn scan(&mut self) -> Result<Vec<MotorInfo>, DeviceError> {
        Ok(self
            .servos
            .motors()
            .into_iter()
            .map(|motor| MotorInfo {
                id: address(motor.node),
                model: motor.model.into(),
                range: [angle(motor.lowest_count), angle(motor.highest_count)],
                max_speed: speed_radians(f64::from(motor.top_centirpm)),
                reports_position: true,
                counts_position: false,
                reports_load: true,
            })
            .collect())
    }

    fn read(&mut self, id: &MotorId) -> Result<MotorState, DeviceError> {
        let motor = self.find(id)?;
        let now = self.servos.feedback(motor.node).ok_or_else(|| silent(id))?;
        Ok(MotorState {
            id: id.clone(),
            time: Duration::from_micros(now.micros),
            position: Some(angle(now.position_counts)),
            velocity: Some(speed_radians(f64::from(now.speed_centirpm))),
            load: Some(f64::from(now.current_milliamps) / f64::from(motor.rated_milliamps)),
            temperature_celsius: Some(f64::from(now.temperature_decicelsius) / 10.0),
            power_watts: None,
        })
    }

    fn set_goal(&mut self, id: &MotorId, position: f64) -> Result<(), DeviceError> {
        let motor = self.find(id)?;
        if !position.is_finite() {
            return Err(DeviceError::InvalidGoal(id.0.clone()));
        }
        let count = ZERO_COUNT.saturating_add(counts(position).round() as i32);
        let sent = self.servos.move_to(motor.node, count);
        sent.ok_or_else(|| silent(id))
    }

    fn set_caps(&mut self, id: &MotorId, speed: f64, torque: f64) -> Result<(), DeviceError> {
        let motor = self.find(id)?;
        // Rounded down, so that a cap is never raised.
        let speed = centirpm(speed.max(0.0)).floor() as u32;
        let current = (torque.clamp(0.0, 1.0) * f64::from(motor.rated_milliamps)).floor() as u16;
        let sent = self.servos.limit(motor.node, speed, current);
        sent.ok_or_else(|| silent(id))
    }

    fn set_torque(&mut self, id: &MotorId, on: bool) -> Result<(), DeviceError> {
        let motor = self.find(id)?;
        let sent = self.servos.enable(motor.node, on);
        sent.ok_or_else(|| silent(id))
    }
}

impl OutputBus for CountDriver {
    fn outputs(&mut self) -> Result<Vec<OutputInfo>, DeviceError> {
        self.channels.outputs()
    }

    fn set_output(&mut self, id: &str, value: f64) -> Result<(), DeviceError> {
        self.channels.set_output(id, value)
    }
}

impl InputBus for CountDriver {
    fn inputs(&mut self) -> Result<Vec<InputInfo>, DeviceError> {
        self.channels.inputs()
    }

    fn read_input(&mut self, id: &str) -> Result<Reading, DeviceError> {
        self.channels.read_input(id)
    }
}
