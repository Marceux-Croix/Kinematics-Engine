//! The real safety process, over its real messages.

use device::{MotorBus, MotorId, conformance};
use safety::{GuardedBus, messages::Mode};
use std::{process::Command, thread, time::Duration};

fn start(motors: &str) -> Result<GuardedBus, device::DeviceError> {
    let mut command = Command::new(env!("CARGO_BIN_EXE_safety-process"));
    command.args(["--motors", motors]);
    GuardedBus::start(command)
}

#[test]
fn the_guarded_bus_passes_the_shared_motor_checks() {
    let mut bus = start("sim:random:4:2").unwrap();
    bus.area_is_clear().unwrap();
    let alive = bus.clone();
    conformance::check_motor_bus(&mut bus, |time| {
        thread::sleep(time);
        alive.say_alive().unwrap();
    });
    assert_eq!(bus.mode(), (Mode::Ready, None));
}

#[test]
fn a_silent_core_is_noticed() {
    let mut bus = start("sim:desktop").unwrap();
    bus.area_is_clear().unwrap();
    bus.set_goal(&MotorId("1".into()), 0.6).unwrap();
    thread::sleep(Duration::from_millis(400));
    assert_eq!(bus.mode().0, Mode::Stopped);
}

#[test]
fn an_unknown_backend_is_reported() {
    let error = start("quantum").err().unwrap().to_string();
    assert!(error.contains("quantum"), "{error}");
}
