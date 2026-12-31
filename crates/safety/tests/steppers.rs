//! The start option that turns simulated motors into steppers that only count their steps.

use device::MotorBus;
use safety::GuardedBus;
use std::process::Command;

#[test]
fn simulated_steppers_say_that_they_only_count() {
    for (readings, counts) in [("steps", true), ("steps:1:4:1", true), ("load", false)] {
        let mut safety = Command::new(env!("CARGO_BIN_EXE_safety-process"));
        safety.args(["--motors", "sim:desktop", "--sim-readings", readings]);
        let motors = GuardedBus::start(safety).unwrap().scan().unwrap();
        assert!(!motors.is_empty());
        assert!(motors.iter().all(|motor| motor.counts_position == counts));
    }
}

/// A corrected count changes what the main program reads and asks, and moves nothing by itself.
#[test]
fn a_corrected_count_is_a_new_place_for_the_same_motor() {
    let mut safety = Command::new(env!("CARGO_BIN_EXE_safety-process"));
    safety.args(["--motors", "sim:desktop", "--sim-readings", "steps"]);
    let mut motors = GuardedBus::start(safety).unwrap();
    let before = motors.scan().unwrap()[1].clone();
    let at = |motors: &mut GuardedBus| motors.read(&before.id).unwrap().position.unwrap();
    let first = at(&mut motors);
    motors.correct_count(&before.id, 0.2).unwrap();
    let mut other = motors.clone();
    assert!((at(&mut other) - first - 0.2).abs() < 1e-9);
    let range = other.scan().unwrap()[1].range;
    assert!((range[0] - before.range[0] - 0.2).abs() < 1e-9);
    // The goal is a place too, so going there is no motion.
    motors.area_is_clear().unwrap();
    motors.set_goal(&before.id, first + 0.2).unwrap();
    std::thread::sleep(std::time::Duration::from_millis(300));
    assert!((at(&mut motors) - first - 0.2).abs() < 1e-3);
}

#[test]
fn the_count_of_a_motor_that_measures_cannot_be_corrected() {
    let mut safety = Command::new(env!("CARGO_BIN_EXE_safety-process"));
    safety.args(["--motors", "sim:desktop"]);
    let mut motors = GuardedBus::start(safety).unwrap();
    let id = motors.scan().unwrap()[0].id.clone();
    assert!(motors.correct_count(&id, 0.1).is_err());
}
