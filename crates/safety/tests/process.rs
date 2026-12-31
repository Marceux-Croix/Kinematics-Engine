//! The real safety process, over its real messages.

use device::{DeviceError, MotorBus, MotorId, conformance};
use safety::{GuardedBus, messages::Mode};
use std::{process::Command, thread, time::Duration};

fn start(motors: &str) -> Result<GuardedBus, DeviceError> {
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

#[test]
fn caps_that_are_not_numbers_are_refused() {
    let mut bus = start("sim:desktop").unwrap();
    let id = MotorId("1".into());
    let refused = Err(DeviceError::InvalidGoal("1".into()));
    assert_eq!(bus.set_caps(&id, f64::NAN, 0.5), refused);
    assert_eq!(bus.set_caps(&id, 0.5, f64::INFINITY), refused);
    assert_eq!(bus.set_caps(&id, 0.5, 0.5), Ok(()));
}

/// A process that ended but was not waited for still has a number, so `kill -0` finds it.
#[cfg(unix)]
#[test]
fn the_process_is_gone_after_the_last_clone() {
    let folder = tempfile::tempdir().unwrap();
    let note = folder.path().join("number");
    let mut command = Command::new("sh");
    command.args([
        "-c",
        "echo $$ > \"$1\"; exec \"$2\" --motors sim:desktop",
        "sh",
    ]);
    command.arg(&note).arg(env!("CARGO_BIN_EXE_safety-process"));
    let bus = GuardedBus::start(command).unwrap();
    let number = std::fs::read_to_string(note).unwrap();
    let exists = || {
        let mut look = Command::new("kill");
        look.args(["-0", number.trim()]);
        look.output().unwrap().status.success()
    };
    let clone = bus.clone();
    drop(bus);
    assert!(exists() && clone.say_alive().is_ok());
    let begun = std::time::Instant::now();
    drop(clone);
    assert!(!exists());
    assert!(begun.elapsed() < Duration::from_secs(1));
}

/// Ctrl-C in a terminal goes to every process of the group. The safety process must outlive the core
/// to stop the motors.
#[cfg(unix)]
#[test]
fn a_ctrl_c_for_the_core_does_not_end_the_safety_process() {
    let folder = tempfile::tempdir().unwrap();
    let note = folder.path().join("group");
    let mut command = Command::new("sh");
    command.args([
        "-c",
        "ps -o pgid= -p $$ > \"$1\"; exec \"$2\" --motors sim:desktop",
        "sh",
    ]);
    command.arg(&note).arg(env!("CARGO_BIN_EXE_safety-process"));
    let _bus = GuardedBus::start(command).unwrap();
    let own = Command::new("ps")
        .args(["-o", "pgid=", "-p", &std::process::id().to_string()])
        .output()
        .unwrap();
    let own = String::from_utf8(own.stdout).unwrap();
    let group = std::fs::read_to_string(note).unwrap();
    assert!(!group.trim().is_empty() && group.trim() != own.trim());
}
