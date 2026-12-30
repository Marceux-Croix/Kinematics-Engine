//! The model file gives back exactly the numbers that were written.

use mechanism::{from_json, to_json};

#[test]
fn a_file_gives_back_every_number_exactly() {
    let mut model = sim::so101().mechanism;
    for step in 0..500 {
        let value = (0.1 + 0.37 * f64::from(step)).sin();
        for joint in &mut model.joints {
            joint.origin.value.translation.vector *= 0.999_999_7;
            joint.range.value = [value - 1.0, value + 1.0];
        }
        let read = from_json(&to_json(&model).unwrap()).unwrap();
        assert_eq!(read, model, "step {step}");
    }
}
