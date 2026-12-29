//! A driver plugin in the sandbox, behind the device interfaces.

mod common;

use device::{DeviceError, MotorBus, conformance};
use plugins::{DriverBus, Fault, Kind, Manifest, Slot};
use std::thread;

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
