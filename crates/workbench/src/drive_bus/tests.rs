use super::*;
use mechanism::{ActuationTerm, JointId};
use sim::design_by_name;
use std::{collections::BTreeMap, time::Duration};

/// Motors that are at their goals at once.
#[derive(Default)]
struct Still(BTreeMap<String, f64>);

impl MotorBus for Still {
    fn scan(&mut self) -> Result<Vec<MotorInfo>, DeviceError> {
        Ok(vec![])
    }
    fn read(&mut self, id: &MotorId) -> Result<MotorState, DeviceError> {
        Ok(MotorState {
            id: id.clone(),
            time: Duration::ZERO,
            position: self.0.get(&id.0).copied(),
            velocity: None,
            load: None,
            temperature_celsius: None,
            power_watts: None,
        })
    }
    fn set_goal(&mut self, id: &MotorId, position: f64) -> Result<(), DeviceError> {
        self.0.insert(id.0.clone(), position);
        Ok(())
    }
    fn set_caps(&mut self, _: &MotorId, _: f64, _: f64) -> Result<(), DeviceError> {
        Ok(())
    }
    fn set_torque(&mut self, _: &MotorId, _: bool) -> Result<(), DeviceError> {
        Ok(())
    }
}

#[test]
fn two_motors_of_one_joint_turn_as_one_and_an_idle_motor_is_not_there() {
    let mut model = design_by_name("desktop").unwrap().mechanism;
    // Motor "2" turns the other way, half as far. Motor "3" moves nothing.
    let term = |motor: &str, ratio| ActuationTerm {
        motor: MotorAddress(motor.into()),
        joint: JointId(0),
        ratio,
    };
    model.actuation.terms = vec![term("1", 0.5), term("2", -1.0)];
    let motor = |id: &str| MotorInfo {
        id: MotorId(id.into()),
        model: "test".into(),
        range: [-2.0, 2.0],
        max_speed: 4.0,
        reports_position: true,
        counts_position: false,
        reports_load: true,
    };
    let motors = ["1", "2", "3"].map(motor);
    let joining = Joining::new(&model, &motors, &[0.2, 0.1, 0.3]);
    let joined = joining.motors();
    assert_eq!(joined.len(), 1);
    // Motor 2 reaches its stop first: 0.1 - 0.5 * (p - 0.2) stays inside 2.
    assert_eq!(joined[0].range, [-2.0, 2.0]);
    assert_eq!(joining.start(), [0.2]);
    let mut real = Still::default();
    let id = joined[0].id.clone();
    let mut bus = joining.over(&mut real);
    bus.set_goal(&id, 0.6).unwrap();
    let read = bus.read(&id).unwrap().position.unwrap();
    assert!((read - 0.6).abs() < 1e-12);
    assert!((real.0["2"] - (0.1 - 0.2)).abs() < 1e-12, "{:?}", real.0);
    assert!(!real.0.contains_key("3"));
    assert_eq!(joining.real(&[0.6])[2], 0.3);
}
