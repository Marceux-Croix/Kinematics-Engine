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
    let by_goal = refused(|bank| bank.servos[0].registers[10] = 8);
    assert!(by_goal.contains("torque on by itself"), "{by_goal}");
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

#[test]
fn a_servo_that_also_obeys_a_second_id_is_refused() {
    // Motor 2 would copy every goal of motor 1.
    let second = refused(|bank| bank.servos[1].registers[12] = 1);
    assert!(
        second.contains("motor 2") && second.contains("second id"),
        "{second}"
    );
}

/// A line on which the answers to some requests come too late, but in their order.
struct Late {
    line: SimLink,
    /// The number of the requests whose answers are late.
    late: std::ops::Range<usize>,
}

impl Link for Late {
    fn send(&mut self, bytes: &[u8]) -> Result<(), LinkError> {
        let is_late = self.late.contains(&self.line.messages());
        let latency = if is_late { 30 } else { 1 };
        self.line.set_latency(Duration::from_millis(latency));
        self.line.send(bytes)
    }

    fn receive(&mut self, inbox: &mut Vec<u8>, wait: Duration) -> Result<(), LinkError> {
        self.line.receive(inbox, wait)
    }

    fn discard(&mut self) -> Result<(), LinkError> {
        self.line.discard()
    }

    fn set_baud(&mut self, baud: u32) -> Result<(), LinkError> {
        self.line.set_baud(baud)
    }

    fn baud(&self) -> u32 {
        self.line.baud()
    }

    fn now(&self) -> Duration {
        self.line.now()
    }
}

// The model number of an XL330-M288, read as its modes, says "operating mode 4". A motor in mode 5
// or 1 would then be taken for one that keeps a speed cap.
#[test]
fn a_late_answer_is_never_taken_for_another_setting() {
    for first in 0..20 {
        for count in 1..4 {
            let line = SimLink::new(DynamixelBank::new(&[1.0], 5));
            let mut link: Box<dyn Link> = Box::new(Late {
                line,
                late: first..first + count,
            });
            // It may be refused, but not misread.
            if let Ok(Some(found)) = find(&mut link) {
                let facts = &found.facts[0];
                assert_eq!(facts.slowest_cap, f64::INFINITY, "{first}, {count}");
                assert!((facts.max_speed - 10.67).abs() < 0.01, "{first}, {count}");
                assert_eq!(found.servos[0].torque, (GOAL_CURRENT, 1750.0, 1750.0));
            }
        }
    }
}
