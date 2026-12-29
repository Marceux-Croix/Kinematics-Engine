//! The outputs, inputs and idle motors of the machine in words.

use mechanism::{Mechanism, MotorAddress};
use protocol::{ArmState, Hello};
use std::fmt::Write;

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
    for motor in learned.map_or(vec![], idle_motors) {
        let _ = writeln!(
            text,
            "Motor {motor} moves nothing that the cameras can see."
        );
    }
    text
}

/// Motors of a learned model that move no joint of it.
fn idle_motors(model: &Mechanism) -> Vec<&str> {
    let moves = |address: &MotorAddress| {
        let mut terms = model.actuation.terms.iter();
        terms.any(|term| term.motor == *address && term.ratio != 0.0)
    };
    let actuators = model.actuators.iter();
    actuators
        .filter(|actuator| !moves(&actuator.address))
        .map(|actuator| actuator.address.0.as_str())
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use mechanism::Actuator;

    #[test]
    fn a_motor_without_a_joint_is_idle() {
        let mut model = Mechanism::default();
        model.actuators.push(Actuator {
            address: MotorAddress("3".into()),
            reports_position: true,
            reports_load: true,
            torque_limit: None,
            speed_limit: None,
        });
        assert_eq!(idle_motors(&model), ["3"]);
    }
}
