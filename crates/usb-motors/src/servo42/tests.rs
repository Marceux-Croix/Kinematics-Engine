use super::*;
use crate::doubles::{SimLink, StepperBank};

fn look(change: impl FnOnce(&mut StepperBank)) -> (Result<Option<Found>, String>, SimLink) {
    let mut bank = StepperBank::new(&[1.0, -2.0]);
    change(&mut bank);
    let line = SimLink::new(bank);
    let mut link: Box<dyn Link> = Box::new(line.clone());
    (find(&mut link), line)
}

#[test]
fn positions_count_turns_in_both_directions() {
    // The examples of the manual: 3FF0 and 3FF0 less one turn.
    let steps = |data: [u8; 6]| (position(&data) / STEP).round();
    assert_eq!(steps([0, 0, 0, 0, 0x3F, 0xF0]), 16_368.0);
    assert_eq!(steps([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0]), -16.0);
}

#[test]
fn steppers_that_are_not_set_up_are_refused() {
    let reason = |change: fn(&mut StepperBank)| look(change).0.err().expect("a refusal");
    let pulse = reason(|bank| bank.steppers[1].mode = 2);
    assert!(
        pulse.contains("motor 2") && pulse.contains("SR_vFOC"),
        "{pulse}"
    );
    let old = reason(|bank| bank.steppers[0].firmware = [1, 0, 6]);
    assert!(old.contains("older than 1.0.7"), "{old}");
}

#[test]
fn the_speed_cap_holds_for_every_number_of_microsteps() {
    for microsteps in [8, 16, 64, 128] {
        let (found, line) = look(|bank| bank.steppers[0].microsteps = microsteps);
        let mut motors = found.unwrap().unwrap().open(Box::new(line.clone()));
        motors.set_torque(0, true).unwrap();
        let caps = Caps {
            speed: 0.5,
            torque: 0.3,
            goal: 2.0,
        };
        assert!(motors.set_caps(0, caps).unwrap());
        let speed = line.shaft(0, |shaft| shaft.speed);
        assert!(
            speed <= 0.5 && speed > 0.2,
            "{microsteps} microsteps: {speed}"
        );
    }
}

#[test]
fn the_current_never_passes_what_the_owner_set() {
    let (found, line) = look(|bank| bank.steppers[0].current = 400);
    let mut motors = found.unwrap().unwrap().open(Box::new(line.clone()));
    let caps = Caps {
        speed: 0.5,
        torque: 0.8,
        goal: 1.0,
    };
    assert!(motors.set_caps(0, caps).unwrap());
    motors.set_torque(0, true).unwrap();
    assert_eq!(line.shaft(0, |shaft| shaft.torque_at_start), Some(0.25));
}

#[test]
fn a_released_shaft_is_a_fault() {
    let (found, line) = look(|_| {});
    let mut motors = found.unwrap().unwrap().open(Box::new(line.clone()));
    motors.set_torque(0, true).unwrap();
    line.shaft(0, |shaft| shaft.on = false);
    let answers = [motors.read(&[0, 1]).unwrap(), motors.read(&[0, 1]).unwrap()];
    assert!(
        answers
            .iter()
            .any(|both| matches!(both[0], Answer::Fault(_)))
    );
}
