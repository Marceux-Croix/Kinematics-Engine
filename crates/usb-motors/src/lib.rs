//! Real motors on the USB ports of the computer, as one `device::MotorBus`.
//!
//! `open` finds the ports, the line speed, the protocol and the motors by itself. `identify` tries
//! the protocols, `chain` keeps the motors on one port safe, and `bus` joins the ports. A protocol
//! is one module that implements `protocol::Protocol`: `feetech`, `dynamixel`, `servo42` and `grbl`.
//!
//! Only the safety process may open this bus. No real motor has been moved with it yet: all tests
//! use simulated devices that speak the protocols byte by byte.

mod bus;
mod chain;
#[cfg(any(test, feature = "doubles"))]
pub mod doubles;
mod dynamixel;
mod feetech;
mod grbl;
mod identify;
pub mod link;
mod ports;
mod protocol;
mod serial_link;
mod servo42;

pub use bus::UsbMotorBus;
pub use identify::identify;

use device::DeviceError;
use serial_link::SerialLink;
use std::{path::Path, path::PathBuf, thread};

/// Opens the motors on one port, or on every USB port when `port` is empty. Every motor then holds
/// the place where it is.
///
/// Fails when there is no motor, and when a motor was found that cannot be used, because a machine
/// that lacks a motor must not start. A port without motors is passed over.
pub fn open(port: &str) -> Result<UsbMotorBus, DeviceError> {
    let ports = if port.is_empty() {
        let found = ports::usb_ports();
        found.map_err(|error| DeviceError::Lost(format!("the ports cannot be listed: {error}")))?
    } else {
        vec![PathBuf::from(port)]
    };
    // Each port takes some seconds, so they are looked at together.
    let results: Vec<_> = thread::scope(|scope| {
        let searches: Vec<_> = ports
            .iter()
            .map(|port| scope.spawn(|| open_port(port)))
            .collect();
        let results = searches.into_iter().map(|search| search.join());
        results
            .map(|result| result.unwrap_or_else(|_| Err("the search ended early".into())))
            .collect()
    });
    let mut opened = vec![];
    for (port, result) in ports.iter().zip(results) {
        let name = port.file_name().unwrap_or(port.as_os_str());
        let name = name.to_string_lossy().into_owned();
        match result {
            Ok(Some(chain)) => opened.push((name, chain)),
            Ok(None) => {}
            Err(reason) => return Err(DeviceError::Lost(format!("port {name}: {reason}"))),
        }
    }
    if opened.is_empty() {
        let names: Vec<_> = ports
            .iter()
            .map(|port| port.display().to_string())
            .collect();
        return Err(DeviceError::Lost(if names.is_empty() {
            "no USB port with a motor adapter was found".into()
        } else {
            format!("no motor answers on {}", names.join(", "))
        }));
    }
    Ok(UsbMotorBus::new(opened))
}

fn open_port(port: &Path) -> Result<Option<chain::Chain>, String> {
    let link = SerialLink::open(port).map_err(|error| error.0)?;
    identify(Box::new(link))
}
