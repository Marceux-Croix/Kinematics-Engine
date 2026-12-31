use super::*;
use crate::doubles::{FeetechBank, SimLink};

fn open(bank: FeetechBank) -> (Feetech, SimLink) {
    let line = SimLink::new(bank);
    let mut link: Box<dyn Link> = Box::new(line.clone());
    let found = find(&mut link).unwrap().expect("servos");
    (found.open(link).unwrap(), line)
}

fn refused(change: impl FnOnce(&mut FeetechBank)) -> String {
    let mut bank = FeetechBank::new(&[1.0, 2.0]);
    change(&mut bank);
    let mut link: Box<dyn Link> = Box::new(SimLink::new(bank));
    find(&mut link).err().expect("a refusal")
}

#[test]
fn the_facts_come_from_the_registers() {
    let mut bank = FeetechBank::new(&[1.0, 2.0]);
    bank.servos[1].registers[5] = 17;
    bank.servos[1].registers[9..13].copy_from_slice(&[0, 4, 0, 12]);
    let (motors, _) = open(bank);
    let [first, second] = motors.facts() else {
        panic!("two motors")
    };
    assert_eq!(first.model, "Feetech STS3215");
    assert_eq!(second.address, "17");
    assert_eq!(second.range, [1024.0 * STEP, 3072.0 * STEP]);
    assert!((first.max_speed - 5.2).abs() < 0.05);
}

#[test]
fn servos_that_would_not_hold_or_cannot_be_capped_are_refused() {
    let wheel = refused(|bank| bank.servos[1].registers[33] = 1);
    assert!(
        wheel.contains("motor 2") && wheel.contains("position mode"),
        "{wheel}"
    );
    let scs = refused(|bank| bank.servos[0].registers[3..5].copy_from_slice(&[5, 15]));
    assert!(scs.contains("only the STS series"), "{scs}");
    refused(|bank| bank.servos[0].registers[30] = 2);
    refused(|bank| bank.servos[0].registers[9..13].fill(9));
}

#[test]
fn a_state_is_read_in_the_units_of_the_table() {
    let reply = |error, data: [u8; 8]| Reply {
        id: 1,
        error,
        data: data.to_vec(),
    };
    let good = state(
        &reply(1, [0x18, 0x05, 0x32, 0x80, 0xF4, 0x05, 74, 35]),
        Duration::ZERO,
    );
    let Answer::Good(reading) = good else {
        panic!("{good:?}")
    };
    assert_eq!(reading.position, 1304.0 * STEP);
    // 50 steps for each second are 0.732 turns for each minute.
    assert!((reading.velocity.unwrap() + 0.732 * TAU / 60.0).abs() < 1e-3);
    assert_eq!(reading.load, Some(-0.5));
    assert_eq!(reading.temperature_celsius, Some(35.0));
    let overload = state(&reply(1 << 5, [0; 8]), Duration::ZERO);
    assert!(matches!(overload, Answer::Fault(_)));
}

#[test]
fn servos_without_the_common_request_are_read_one_by_one() {
    let mut bank = FeetechBank::new(&[1.0, 2.0, 3.0]);
    bank.knows_sync_read = false;
    let (mut motors, line) = open(bank);
    assert!(!motors.groups);
    let before = line.messages();
    let answers = motors.read(&[0, 1, 2]).unwrap();
    assert!(answers.iter().all(|a| matches!(a, Answer::Good(_))));
    assert_eq!(line.messages() - before, 3);
}

#[test]
fn a_cap_of_nothing_is_never_written_as_no_limit() {
    let (mut motors, line) = open(FeetechBank::new(&[1.0]));
    let caps = Caps {
        speed: 0.0,
        torque: 0.0,
        goal: 1.0,
    };
    assert!(motors.set_caps(0, caps).unwrap());
    assert!(line.shaft(0, |shaft| shaft.speed) < 0.002);
    assert_eq!(steps(-STEP), [1, 0x80]);
}

#[test]
fn a_servo_that_turns_more_than_once_must_report_its_turns() {
    // Without this bit the position starts at 0 again after each turn.
    let wraps = refused(|bank| bank.servos[1].registers[9..13].fill(0));
    assert!(
        wraps.contains("motor 2") && wraps.contains("address 18"),
        "{wraps}"
    );
    let mut bank = FeetechBank::new(&[1.0]);
    bank.servos[0].registers[9..13].fill(0);
    bank.servos[0].registers[18] = 12 | 1 << 4;
    let (motors, _) = open(bank);
    assert_eq!(motors.facts()[0].range, [-FARTHEST * STEP, FARTHEST * STEP]);
}
