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
