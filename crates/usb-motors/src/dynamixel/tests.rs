use super::*;
use crate::doubles::{DynamixelBank, SimLink};

fn look(bank: DynamixelBank) -> Result<Option<Found>, String> {
    let mut link: Box<dyn Link> = Box::new(SimLink::new(bank));
    find(&mut link)
}

fn refused(change: impl FnOnce(&mut DynamixelBank)) -> String {
    let mut bank = DynamixelBank::new(&[1.0, 2.0], 3);
    change(&mut bank);
    look(bank).err().expect("a refusal")
}

#[test]
fn the_facts_come_from_the_registers() {
    let mut bank = DynamixelBank::new(&[1.0, 2.0], 3);
    bank.servos[1].registers[11] = 5;
    let found = look(bank).unwrap().unwrap();
    let [first, second] = &found.facts[..] else {
        panic!("two motors")
    };
    assert_eq!(first.model, "Dynamixel XL330-M288");
    assert_eq!(first.range, [0.0, 4095.0 * STEP]);
    // 445 units of 0.229 turns per minute.
    assert!((first.max_speed - 10.67).abs() < 0.01);
    assert!(first.keeps_zero && !second.keeps_zero);
    assert_eq!(second.range[1], 256.0 * TAU);
    assert_eq!(second.slowest_cap, f64::INFINITY);
}

#[test]
fn servos_that_cannot_go_to_positions_at_a_speed_are_refused() {
    let wheel = refused(|bank| bank.servos[1].registers[11] = 1);
    assert!(
        wheel.contains("motor 2") && wheel.contains("operating mode 1"),
        "{wheel}"
    );
    let time = refused(|bank| bank.servos[0].registers[10] = 4);
    assert!(time.contains("drive mode"), "{time}");
    let model = refused(|bank| bank.servos[0].registers[0] = 1);
    assert!(model.contains("unknown model number"), "{model}");
}

#[test]
fn a_state_is_read_in_the_units_of_the_table() {
    let mut data = vec![0; 21];
    data[..2].copy_from_slice(&(-875i16).to_le_bytes());
    data[2..6].copy_from_slice(&(-100i32).to_le_bytes());
    data[6..10].copy_from_slice(&(-2048i32).to_le_bytes());
    data[20] = 40;
    let servo = Servo {
        id: 1,
        torque: (GOAL_PWM, FULL_PWM, FULL_PWM),
        top_speed: 445.0,
        full_load: 1750.0,
    };
    let mut status = Status {
        id: 1,
        alert: false,
        error: 0,
        data,
    };
    let Answer::Good(reading) = state(&status, &servo, Duration::ZERO) else {
        panic!("a reading")
    };
    assert!((reading.position + std::f64::consts::PI).abs() < 1e-9);
    assert!((reading.velocity.unwrap() + 2.398).abs() < 1e-3);
    assert_eq!(reading.load, Some(-0.5));
    assert_eq!(reading.temperature_celsius, Some(40.0));
    status.alert = true;
    let fault = state(&status, &servo, Duration::ZERO);
    assert!(matches!(fault, Answer::Fault(_)));
}
