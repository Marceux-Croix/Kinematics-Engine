//! The webcams of this computer in words.

use std::fmt::Write;
use webcam::Listed;

/// One line for each webcam, with the start option that names it.
pub fn describe(found: &[Listed]) -> String {
    let mut text = String::new();
    for (place, camera) in found.iter().enumerate() {
        let _ = writeln!(text, "--camera usb:{}  {}", place + 1, camera.name);
    }
    if text.is_empty() {
        text.push_str("No webcam was found.\n");
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_webcam_has_its_option() {
        let camera = Listed {
            name: "Cam".into(),
            id: "port".into(),
        };
        assert_eq!(describe(&[camera]), "--camera usb:1  Cam\n");
        assert_eq!(describe(&[]), "No webcam was found.\n");
    }
}
