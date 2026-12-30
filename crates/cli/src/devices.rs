//! The outputs and inputs of the machine in words, and what is not known of a motor.

use protocol::{ArmState, Hello};
use std::fmt::Write;

/// Lists each output and input with its present value and safe range, and, for a
/// learned machine, the notes about single motors.
pub fn describe(hello: &Hello, state: &ArmState) -> String {
    let mut text = String::new();
    for output in &hello.outputs {
        let now = state.outputs.iter().find(|value| value.id == output.id);
        let now = now.map_or("not known".into(), |value| value.value.to_string());
        let [low, high] = output.range;
        let _ = writeln!(
            text,
            "output {}: {now} {} ({}), safe from {low} to {high}, at rest {}",
            output.id, output.unit, output.quantity, output.safe
        );
    }
    for input in &hello.inputs {
        let now = state.readings.iter().find(|reading| reading.id == input.id);
        let now = now
            .and_then(|reading| reading.value)
            .map_or("no value".into(), |value| format!("{value:.1}"));
        let [low, high] = input.range;
        let _ = writeln!(
            text,
            "input {}: {now} {} ({}), safe from {low} to {high}",
            input.id, input.unit, input.quantity
        );
    }
    if text.is_empty() {
        text.push_str("This machine has no other outputs or inputs.\n");
    }
    let learned = hello.model.as_ref().filter(|_| hello.learned);
    for (motor, note) in learned.iter().flat_map(|model| &model.motor_notes) {
        let _ = writeln!(text, "Motor {}: {note}.", motor.0);
    }
    text
}
