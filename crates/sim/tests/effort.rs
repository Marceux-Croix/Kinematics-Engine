//! What the simulated motors report about their effort, and a weight fastened to a part.

use device::{MotorBus, MotorId, conformance};
use mechanism::LinkId;
use nalgebra::Point3;
use sim::{Clock, PowerMeter, Readings, SimMotorBus, SimWorld, so101};
use std::time::Duration;

#[test]
fn every_kind_of_reading_passes_the_motor_checks() {
    for readings in [
        Readings::cheap_load(),
        Readings::power(PowerMeter::Servo),
        Readings::power(PowerMeter::Stepper),
        Readings::nothing(),
    ] {
        let clock = Clock::manual();
        let world = SimWorld::new(so101(), clock.clone());
        let mut bus = SimMotorBus::with_readings(world, readings);
        conformance::check_motor_bus(&mut bus, |time| clock.wait(time));
        let state = bus.read(&MotorId("2".into())).unwrap();
        assert_eq!(state.load.is_some(), readings.load);
        assert_eq!(state.power_watts.is_some(), readings.power.is_some());
    }
}

#[test]
fn a_fastened_weight_loads_the_motors_until_it_is_taken_off() {
    let clock = Clock::manual();
    let world = SimWorld::new(so101(), clock.clone());
    let mut bus = SimMotorBus::new(world.clone());
    let load = |bus: &mut SimMotorBus| {
        clock.wait(Duration::from_millis(100));
        bus.read(&MotorId("2".into())).unwrap().load.unwrap()
    };
    let bare = load(&mut bus);
    world.fasten(Some((LinkId(6), Point3::new(0.0, 0.0, 0.05), 0.5)));
    assert!((load(&mut bus) - bare).abs() > 0.1);
    world.fasten(None);
    assert_eq!(load(&mut bus), bare);
}
