//! The safety process with a driver plugin for a motor family that it does not know.
//! `cargo test --workspace` builds the plugin.

use device::{DeviceError, InputBus, MotorBus, MotorId, OutputBus};
use safety::{GuardedBus, messages::Mode};
use std::{env::consts::EXE_SUFFIX, fs, path::Path, process::Command, thread, time::Duration};
use tempfile::TempDir;

/// A plugins folder with the driver installed in it.
fn plugins() -> TempDir {
    let plugins = tempfile::tempdir().unwrap();
    let folder = plugins.path().join("count-servo");
    fs::create_dir(&folder).unwrap();
    let process = Path::new(env!("CARGO_BIN_EXE_safety-process"));
    let name = format!("count_servo{EXE_SUFFIX}");
    let program = process.parent().unwrap().join("examples").join(&name);
    fs::copy(&program, folder.join(name))
        .unwrap_or_else(|_| panic!("{} is missing; test the workspace", program.display()));
    let manifest = include_str!("../../plugins/examples/count_servo/plugin.toml");
    fs::write(folder.join("plugin.toml"), manifest).unwrap();
    plugins
}

fn start(plugins: &TempDir, approve: bool) -> Result<GuardedBus, DeviceError> {
    let mut command = Command::new(env!("CARGO_BIN_EXE_safety-process"));
    command.args(["--motors", "plugin:count-servo", "--plugins"]);
    command.arg(plugins.path());
    if approve {
        command.args(["--allow-program", "count-servo"]);
    }
    GuardedBus::start(command)
}

#[test]
fn a_driver_is_not_used_without_approval() {
    let error = start(&plugins(), false).err().unwrap().to_string();
    assert!(error.contains("count-servo"), "{error}");
}

#[test]
fn the_driver_is_started_scanned_moved_and_read() {
    let plugins = plugins();
    let mut bus = start(&plugins, true).unwrap();
    let motors = bus.scan().unwrap();
    assert_eq!(motors.len(), 6);
    let id = MotorId("can:0x141".into());
    assert_eq!(motors[0].id, id);

    bus.area_is_clear().unwrap();
    let start = bus.read(&id).unwrap().position.unwrap();
    let goal = start + 0.3;
    for _ in 0..100 {
        bus.set_goal(&id, goal).unwrap();
        thread::sleep(Duration::from_millis(20));
        bus.say_alive().unwrap();
    }
    // A stop is the usual reason for a missed goal, so it is shown first.
    assert_eq!(bus.mode(), (Mode::Ready, None));
    let reached = bus.read(&id).unwrap().position.unwrap();
    assert!((reached - goal).abs() < 0.01, "{reached} is not {goal}");

    let output = bus.outputs().unwrap().remove(0);
    bus.set_output(&output.id, 0.5).unwrap();
    let input = bus.inputs().unwrap().remove(0);
    for _ in 0..10 {
        thread::sleep(Duration::from_millis(20));
        bus.say_alive().unwrap();
    }
    assert_eq!(bus.output_values(), [(output.id.clone(), 0.5)]);
    assert!(bus.read_input(&input.id).unwrap().value.is_some());
    bus.stop().unwrap();
    thread::sleep(Duration::from_millis(100));
    assert_eq!(bus.output_values(), [(output.id, output.safe)]);
}
