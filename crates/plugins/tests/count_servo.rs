//! The driver plugin for the second motor family keeps the promises of the device
//! interfaces.

use device::{MotorBus, conformance};
use plugins::DriverBus;
use std::{env::consts::EXE_SUFFIX, fs, thread};
use tempfile::TempDir;

/// Installs the plugin as a user would: its description and its program in a folder.
fn installed() -> TempDir {
    let folder = tempfile::tempdir().unwrap();
    let test = std::env::current_exe().unwrap();
    let name = format!("count_servo{EXE_SUFFIX}");
    // Where the test lies below the build folder differs between cargo's versions.
    let mut built = test
        .ancestors()
        .map(|folder| folder.join("examples").join(&name));
    let program = built.find(|program| program.exists()).unwrap();
    fs::copy(program, folder.path().join(name)).unwrap();
    let manifest = include_str!("../examples/count_servo/plugin.toml");
    fs::write(folder.path().join("plugin.toml"), manifest).unwrap();
    folder
}

#[test]
fn the_driver_passes_the_shared_device_checks() {
    let folder = installed();
    let mut driver = DriverBus::load(folder.path(), true).unwrap();
    let motors = driver.scan().unwrap();
    assert_eq!(motors.len(), 6);
    assert_eq!(motors[0].id.0, "can:0x141");
    assert!(motors[0].range[1] > 12.0, "two turns to each side");
    conformance::check_motor_bus(&mut driver, thread::sleep);
    conformance::check_output_bus(&mut driver, thread::sleep);
    conformance::check_input_bus(&mut driver, thread::sleep);
}
