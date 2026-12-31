//! The simulated motors behind the motor interface.

use crate::{ArmDesign, Coupling, Readings, SimWorld, sensors::Sensors};
use device::{DeviceError, MotorBus, MotorId, MotorInfo, MotorState};
use mechanism::{JointId, JointKind};
use std::f64::consts::PI;

/// Where a motor may be told to go: one turn, or more for a motor whose stops lie
/// farther apart, as those of a slide do.
pub(crate) fn range(world: &SimWorld, index: usize) -> [f64; 2] {
    let stops = match &world.design().coupling {
        Coupling::Linked(linkage) => linkage.stops.get(index).copied(),
        Coupling::Serial => slide_stops(world.design(), index),
    };
    match stops {
        Some([low, high]) if low < -PI || high > PI => [(low - 1.0).min(-PI), (high + 1.0).max(PI)],
        _ => [-PI, PI],
    }
}

/// Stops of the motor of a sliding joint, in radians. `None` for a turning joint.
fn slide_stops(design: &ArmDesign, joint: usize) -> Option<[f64; 2]> {
    let slide = &design.mechanism.joints[joint];
    (slide.kind.value == JointKind::Sliding).then(|| {
        let map = &design.mechanism.actuation;
        let [a, b] = slide.range.value.map(|end| {
            let goal = map.motor_goal(JointId(joint), end);
            goal.expect("each simulated joint has one motor").1
        });
        [a.min(b), a.max(b)]
    })
}

/// The motors of a simulated world behind the `MotorBus` interface.
pub struct SimMotorBus {
    world: SimWorld,
    sensors: Sensors,
}

impl SimMotorBus {
    /// Makes the motor interface of `world`.
    pub fn new(world: SimWorld) -> Self {
        Self::with_readings(world, Readings::exact_load())
    }

    /// The same, for motors that report other things about their effort.
    pub fn with_readings(world: SimWorld, readings: Readings) -> Self {
        Self {
            world,
            sensors: Sensors::new(readings),
        }
    }

    /// Returns the number of the motor with this id, or `UnknownMotor`.
    fn index(&self, id: &MotorId) -> Result<usize, DeviceError> {
        let index = self.world.servo_index(&id.0);
        index.ok_or_else(|| DeviceError::UnknownMotor(id.0.clone()))
    }
}

impl MotorBus for SimMotorBus {
    fn scan(&mut self) -> Result<Vec<MotorInfo>, DeviceError> {
        let actuators = &self.world.design().mechanism.actuators;
        let load = self.sensors.reports_load();
        Ok(actuators
            .iter()
            .enumerate()
            .map(|(index, actuator)| MotorInfo {
                id: MotorId(actuator.address.0.clone()),
                model: "simulated servo".into(),
                range: range(&self.world, index),
                max_speed: 3.0,
                reports_position: actuator.reports_position,
                counts_position: false,
                reports_load: actuator.reports_load && load,
            })
            .collect())
    }

    fn read(&mut self, id: &MotorId) -> Result<MotorState, DeviceError> {
        let index = self.index(id)?;
        let servo = self.world.with_servo(index, |servo| servo.clone());
        let rated = self.world.design().rated_torque;
        Ok(MotorState {
            id: id.clone(),
            time: self.world.clock().now(),
            position: Some(self.sensors.position(&servo)),
            velocity: Some(servo.velocity),
            load: self.sensors.load(&servo),
            temperature_celsius: Some(servo.temperature),
            power_watts: self.sensors.power(&servo, rated),
        })
    }

    fn set_goal(&mut self, id: &MotorId, position: f64) -> Result<(), DeviceError> {
        let index = self.index(id)?;
        if !position.is_finite() {
            return Err(DeviceError::InvalidGoal(id.0.clone()));
        }
        let [low, high] = range(&self.world, index);
        let goal = position.clamp(low, high);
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
