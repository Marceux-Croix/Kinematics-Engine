//! Finds the serial ports of the computer that a motor adapter can stand behind.

use std::{io, path::PathBuf};

/// Returns the USB serial ports, sorted by name.
pub fn usb_ports() -> io::Result<Vec<PathBuf>> {
    let mut ports = serial2::SerialPort::available_ports()?;
    ports.retain(|port| is_usb(&port.to_string_lossy()));
    ports.sort();
    ports.dedup();
    Ok(ports)
}

/// Whether the name is that of a USB adapter. The other ports of a computer belong to Bluetooth,
/// modems or the console, and nothing may be sent to them unasked.
fn is_usb(name: &str) -> bool {
    let file = name.rsplit('/').next().unwrap_or(name);
    if cfg!(target_os = "macos") {
        // Each adapter also has a "tty" name, which waits for a modem signal when it is opened.
        file.starts_with("cu.usb") || file.starts_with("cu.wch") || file.starts_with("cu.SLAB")
    } else if cfg!(windows) {
        // The name does not say what a port is, and laptops have no other COM ports as a rule.
        file.starts_with("COM")
    } else {
        file.starts_with("ttyUSB") || file.starts_with("ttyACM")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_usb_adapters_are_opened_unasked() {
        let (good, bad): (&[&str], &[&str]) = if cfg!(target_os = "macos") {
            (
                &["/dev/cu.usbmodem58760431", "/dev/cu.usbserial-FT1"],
                &[
                    "/dev/tty.usbmodem58760431",
                    "/dev/cu.Bluetooth-Incoming-Port",
                    "/dev/cu.debug-console",
                ],
            )
        } else if cfg!(windows) {
            (&["COM3"], &["LPT1"])
        } else {
            (
                &["/dev/ttyUSB0", "/dev/ttyACM1"],
                &["/dev/ttyS0", "/dev/tty1"],
            )
        };
        assert!(good.iter().all(|name| is_usb(name)));
        assert!(!bad.iter().any(|name| is_usb(name)));
    }
}
