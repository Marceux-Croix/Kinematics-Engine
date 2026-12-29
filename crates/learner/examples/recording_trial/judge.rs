//! Compares a finished fit with the measured lens. The fit never sees this file.

use estimator::Fit;
use serde_json::Value;
use std::{fs, path::Path};

pub fn lens(fit: &Fit, camera: &Path, scale: f64) -> String {
    let text = fs::read_to_string(camera).expect("the camera file");
    let all: Value = serde_json::from_str(&text).expect("a camera file");
    let number = |name: &str| all["camera"][name].as_f64().expect("a number");
    let focal = 0.5 * (number("fl_x") + number("fl_y"));
    let found = fit.lenses[0];
    format!(
        "focal length: found {:.1}, measured {focal:.1}, error {:+.1}%\n\
         lens center: held at the picture center ({:.0}, {:.0}), measured ({:.1}, {:.1})",
        found.focal / scale,
        100.0 * (found.focal / scale / focal - 1.0),
        found.center[0] / scale,
        found.center[1] / scale,
        number("cx"),
        number("cy")
    )
}
