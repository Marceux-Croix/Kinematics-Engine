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

/// Returns the ports to search: those that `names` lists, separated by commas, or the only USB port.
/// `list` finds the USB ports.
///
/// It chooses none when there are several, because the search is not safe for every device. Some
/// motor controllers take each byte that arrives as a speed, and would run their motors.
pub fn choose(
    names: &str,
    list: impl FnOnce() -> io::Result<Vec<PathBuf>>,
) -> Result<Vec<PathBuf>, String> {
    if !names.is_empty() {
        let mut ports: Vec<_> = names.split(',').map(|name| name.trim().into()).collect();
        if ports.contains(&PathBuf::new()) {
            return Err(format!("{names:?} has a port without a name"));
        }
        ports.sort();
        ports.dedup();
        return Ok(ports);
    }
    let found = list().map_err(|error| format!("the ports cannot be listed: {error}"))?;
    if found.is_empty() {
        return Err("no USB port with a motor adapter was found".into());
    }
    if found.len() > 1 {
        let all: Vec<_> = found
            .iter()
            .map(|port| port.display().to_string())
            .collect();
        return Err(format!(
            "there are {} USB serial ports ({}), and none was opened, because the search could start \
             the motors of another controller; name the port of your motors with \
             --motors usb:<port>, or several with commas between them",
            all.len(),
            all.join(", ")
        ));
    }
    Ok(found)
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
    fn only_a_single_port_is_searched_without_a_name() {
        let list = |names: &[&str]| Ok(names.iter().map(PathBuf::from).collect());
        assert_eq!(choose("", || list(&["a"])), Ok(vec!["a".into()]));
        assert!(choose("", || list(&[])).is_err());
        let refusal = choose("", || list(&["one", "two"])).unwrap_err();
        for word in ["one", "two", "--motors usb:<port>"] {
            assert!(refusal.contains(word), "{refusal}");
        }
    }

    #[test]
    fn named_ports_are_taken_without_a_look_at_the_others() {
        let never = || panic!("the ports were listed");
        let two = Ok(vec!["COM3".into(), "COM4".into()]);
        assert_eq!(choose("COM4, COM3,COM4", never), two);
        assert!(choose("COM3,", || panic!("the ports were listed")).is_err());
    }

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
