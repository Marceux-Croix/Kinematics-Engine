//! A driver plugin in the sandbox, behind the device interfaces.

mod common;

use device::{DeviceError, InputBus, MotorBus, OutputBus, conformance};
use plugins::{DriverBus, Fault, Kind, Manifest, Slot};
use std::{
    thread,
    time::{Duration, Instant},
};

#[test]
fn a_driver_needs_the_approval_of_the_user_even_in_a_sandbox() {
    let folder = common::folder();
    common::write(folder.path(), "driver", "1", &common::driver());
    assert_eq!(Manifest::read(folder.path()).unwrap().kind, Kind::Driver);
    let refused = DriverBus::load(folder.path(), false);
    assert!(matches!(refused, Err(Fault::Unapproved)));
}

#[test]
fn a_driver_offers_outputs_and_inputs() {
    let folder = common::folder();
    common::write(folder.path(), "driver", "1", &common::driver());
    let mut driver = DriverBus::load(folder.path(), true).unwrap();
    assert!(driver.scan().unwrap().is_empty());
    conformance::check_output_bus(&mut driver, thread::sleep);
    conformance::check_input_bus(&mut driver, thread::sleep);
}

#[test]
fn a_plugin_of_another_type_is_not_a_driver() {
    let folder = common::folder();
    common::write(folder.path(), "explorer", "1", &common::explorer());
    let refused = DriverBus::load(folder.path(), true);
    assert!(matches!(refused, Err(Fault::Nonsense(_))));
    assert!(Slot::load(folder.path(), false, &[]).is_ok());
}

#[test]
fn an_unknown_motor_is_named() {
    let folder = common::folder();
    common::write(folder.path(), "driver", "1", &common::driver());
    let mut driver = DriverBus::load(folder.path(), true).unwrap();
    let unknown = driver.read(&device::MotorId("1".into()));
    assert_eq!(unknown, Err(DeviceError::UnknownMotor("1".into())));
}

#[test]
fn a_driver_that_hangs_is_not_asked_again() {
    let folder = common::folder();
    let hang = common::driver_that("(loop $on (br $on))");
    common::write(folder.path(), "driver", "1", &hang);
    let mut driver = DriverBus::load(folder.path(), true).unwrap();
    let begun = Instant::now();
    let lost = driver.set_output("h", 1.0).unwrap_err();
    assert!(matches!(lost, DeviceError::Lost(_)), "{lost}");
    assert!(begun.elapsed() < Duration::from_millis(600));
    // Another call that would work fails too.
    assert!(matches!(driver.read_input("t"), Err(DeviceError::Lost(_))));
}
