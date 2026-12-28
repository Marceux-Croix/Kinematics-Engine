//! The simulated motors behind the motor interface.

use crate::SimWorld;
use device::{DeviceError, MotorBus, MotorId, MotorInfo, MotorState};
use std::f64::consts::PI;

pub struct SimMotorBus {
    world: SimWorld,
}

impl SimMotorBus {
    pub fn new(world: SimWorld) -> Self {
        Self { world }
    }

    fn index(&self, id: &MotorId) -> Result<usize, DeviceError> {
        let index = self.world.servo_index(&id.0);
        index.ok_or_else(|| DeviceError::UnknownMotor(id.0.clone()))
    }
}

impl MotorBus for SimMotorBus {
    fn scan(&mut self) -> Result<Vec<MotorInfo>, DeviceError> {
        let actuators = &self.world.design().mechanism.actuators;
        Ok(actuators
            .iter()
            .map(|actuator| MotorInfo {
                id: MotorId(actuator.address.0.clone()),
                model: "simulated servo".into(),
                range: [-PI, PI],
                max_speed: 3.0,
                reports_position: actuator.reports_position,
                reports_load: actuator.reports_load,
            })
            .collect())
    }

    fn read(&mut self, id: &MotorId) -> Result<MotorState, DeviceError> {
        let index = self.index(id)?;
        let servo = self.world.with_servo(index, |servo| servo.clone());
        Ok(MotorState {
            id: id.clone(),
            time: self.world.clock().now(),
            position: Some(servo.position),
            velocity: Some(servo.velocity),
            load: Some(servo.load),
            temperature_celsius: Some(servo.temperature),
        })
    }

    fn set_goal(&mut self, id: &MotorId, position: f64) -> Result<(), DeviceError> {
        let index = self.index(id)?;
        if !position.is_finite() {
            return Err(DeviceError::InvalidGoal(id.0.clone()));
        }
        let goal = position.clamp(-PI, PI);
        self.world.with_servo(index, |servo| servo.goal = goal);
        Ok(())
    }

    fn set_caps(&mut self, id: &MotorId, speed: f64, torque: f64) -> Result<(), DeviceError> {
        let index = self.index(id)?;
        self.world.with_servo(index, |servo| {
            servo.speed_cap = speed.clamp(0.0, 3.0);
            servo.torque_cap = torque.clamp(0.0, 1.0);
        });
        Ok(())
    }

    fn set_torque(&mut self, id: &MotorId, on: bool) -> Result<(), DeviceError> {
        let index = self.index(id)?;
        self.world.with_servo(index, |servo| {
            servo.torque_on = on;
            servo.goal = servo.position;
        });
        Ok(())
    }
}
