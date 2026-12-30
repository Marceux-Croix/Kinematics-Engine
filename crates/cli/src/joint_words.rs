//! Joint positions in the unit that a person reads and types. A turning joint has
//! degrees. A sliding joint has millimeters after the user gave a size, and the
//! program's own lengths before that.

use mechanism::{JointKind, Mechanism};

/// Shown number for one unit of the model, and the name of the shown unit.
fn unit(model: Option<&Mechanism>, joint: usize) -> (f64, &'static str) {
    let slides = model
        .and_then(|model| model.joints.get(joint))
        .is_some_and(|joint| joint.kind.value == JointKind::Sliding);
    if !slides {
        return (1.0_f64.to_degrees(), "deg");
    }
    match model.and_then(|model| model.millimeters_per_unit.as_ref()) {
        Some(scale) => (scale.value, "mm"),
        None => (1.0, "units"),
    }
}

/// A joint position of the model as text with its unit, for example "30.0 deg".
pub fn shown(model: Option<&Mechanism>, joint: usize, position: f64) -> String {
    let (factor, name) = unit(model, joint);
    let digits = if name == "units" { 4 } else { 1 };
    format!("{:.digits$} {name}", position * factor)
}

/// A typed number as a position of the model.
pub fn typed(model: Option<&Mechanism>, joint: usize, number: f64) -> f64 {
    number / unit(model, joint).0
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim::design_by_name;

    #[test]
    fn a_slide_is_in_millimeters_and_a_turn_in_degrees() {
        // Two sliding jaws, then a roller, one unit a meter.
        let mut model = design_by_name("unit-7").unwrap().mechanism;
        assert_eq!(shown(Some(&model), 0, 0.015), "15.0 mm");
        assert_eq!(typed(Some(&model), 0, 15.0), 0.015);
        assert_eq!(shown(Some(&model), 2, std::f64::consts::PI), "180.0 deg");
        model.millimeters_per_unit = None;
        assert_eq!(shown(Some(&model), 0, 0.015), "0.0150 units");
        assert_eq!(shown(None, 0, std::f64::consts::PI), "180.0 deg");
    }
}
