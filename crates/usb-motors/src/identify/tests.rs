use super::*;
use crate::doubles::{
    DynamixelBank, FeetechBank, GrblBoard, SimLink, StepperBank, Trouble, search,
};

fn models(line: &SimLink) -> Vec<String> {
    let chain = search(line).unwrap().expect("motors");
    let models = chain.facts().iter().map(|facts| facts.model.clone());
    models.collect()
}

#[test]
fn every_protocol_is_found_without_a_word_from_the_user() {
    let lines = [
        ("STS3215", SimLink::new(FeetechBank::new(&[1.0, 2.0]))),
        ("XL330", SimLink::new(DynamixelBank::new(&[1.0, 2.0], 3))),
        ("SERVO42D", SimLink::new(StepperBank::new(&[1.0, 2.0]))),
        ("GRBL", SimLink::new(GrblBoard::new())),
    ];
    for (name, line) in lines {
        let models = models(&line);
        assert!(models.len() >= 2, "{models:?}");
        assert!(
            models.iter().all(|model| model.contains(name)),
            "{models:?}"
        );
        assert_eq!(line.permanent_writes(), 0);
    }
}

#[test]
fn every_line_speed_is_tried() {
    for baud in [57_600, 115_200, 4_000_000] {
        let mut bank = DynamixelBank::new(&[1.0], 3);
        bank.baud = Some(baud);
        // Its answer to a common ping comes late in the real motor.
        assert_eq!(models(&SimLink::new(bank)).len(), 1);
    }
    let mut bank = FeetechBank::new(&[1.0]);
    bank.baud = Some(38_400);
    assert_eq!(models(&SimLink::new(bank)).len(), 1);
}

#[test]
fn an_adapter_that_returns_what_was_sent_is_no_motor() {
    // A line on which nothing answers, but everything comes back.
    let mut bank = FeetechBank::new(&[1.0]);
    bank.servos[0].shaft.gone = true;
    let line = SimLink::new(bank);
    let echo = Trouble {
        echo: true,
        ..Trouble::default()
    };
    line.trouble(echo.clone());
    assert!(search(&line).unwrap().is_none());

    let line = SimLink::new(FeetechBank::new(&[1.0, 2.0]));
    line.trouble(echo);
    assert_eq!(models(&line).len(), 2);
}

#[test]
fn an_empty_port_is_given_up_in_time() {
    let mut bank = FeetechBank::new(&[1.0]);
    bank.servos[0].shaft.gone = true;
    let line = SimLink::new(bank);
    assert!(search(&line).unwrap().is_none());
    let time = line.now().as_secs_f64();
    println!("an empty port takes {time:.1} s");
    assert!(time < 15.0, "{time}");
}

#[test]
fn a_motion_controller_is_refused_without_its_steps_for_one_turn() {
    let line = SimLink::new(GrblBoard::new());
    let refusal = identify(Box::new(line.clone()), None).err().unwrap();
    for word in ["--steps-per-turn", "usually 200", "microsteps"] {
        assert!(refusal.contains(word), "{refusal}");
    }
    // The other protocols do not need the number.
    let servos = SimLink::new(FeetechBank::new(&[1.0]));
    assert!(identify(Box::new(servos), None).unwrap().is_some());
}
