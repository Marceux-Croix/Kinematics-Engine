//! Lost steps of simulated steppers while the machine is driven.

use super::{start_pictures::start_look, test_arm::*, zero_tests::CAMERAS, *};
use crate::zero::{Trust, words};
use std::{f64::consts::TAU, sync::Arc, thread};

/// The cameras see its first three joints well, also when a motor lost a group of steps.
const MACHINE: &str = "random:3:4";
/// Four full steps of the simulated stepper.
const GROUP: f64 = TAU / 50.0;

/// A machine that was just learned, seen by its cameras. `off` turns the start position that the
/// pictures of the learning show.
fn learned(readings: &str, cameras: &[&str], off: &[f64]) -> Arm {
    let model = sim::design_by_name(MACHINE).unwrap().mechanism;
    let knowledge = Knowledge {
        model: Some(model),
        learned: true,
        ..Knowledge::default()
    };
    let off_recorder = Recorder::off();
    let mut arm = simulated(
        MACHINE,
        knowledge,
        cameras,
        off_recorder,
        false,
        Some(readings),
    );
    arm.knowledge.reference = arm.motor_positions().unwrap();
    let look = start_look(MACHINE, &CAMERAS, off);
    arm.watch.learned(look.first_pictures().unwrap());
    arm.zero.start = Some(Arc::new(look));
    arm.zero_pause = Duration::from_millis(100);
    arm.obey(Command::AreaIsClear).unwrap();
    settle(&mut arm);
    arm
}

fn turn(arm: &mut Arm, joint: usize, position: f64) {
    let from = arm.cycle().joints[joint].unwrap();
    arm.obey(Command::SetJoint {
        joint,
        position: from + position,
    })
    .unwrap();
    for _ in 0..500 {
        thread::sleep(CYCLE);
        if !arm.cycle().busy {
            return;
        }
    }
    panic!("the joint never arrives");
}

/// Turns joints to and fro until a check begins, and tells how many moves that took.
fn drive_until_check(arm: &mut Arm) -> usize {
    for number in 0..15 {
        // A motor needs some time to come to rest.
        for _ in 0..40 {
            thread::sleep(CYCLE);
            arm.cycle();
        }
        if arm.check.is_some() {
            return number;
        }
        let way = if number % 4 < 2 { 0.15 } else { -0.15 };
        turn(arm, number % 2, way);
    }
    panic!(
        "no check came: {:?} {:?} {:?}",
        arm.notice, arm.zero.trust, arm.bumped
    );
}

fn until(arm: &mut Arm, done: impl Fn(&Arm) -> bool) {
    for _ in 0..LONGEST_WAIT {
        thread::sleep(CYCLE);
        arm.cycle();
        if done(arm) {
            return;
        }
    }
    panic!("it never came: {:?} {:?}", arm.notice, arm.zero.trust);
}

/// How far the counts of the motors were corrected.
fn corrections(arm: &Arm, ranges: &[[f64; 2]]) -> Vec<f64> {
    let motors = arm.motors.iter().zip(ranges);
    motors.map(|(motor, old)| motor.range[0] - old[0]).collect()
}

#[test]
fn a_normal_run_is_checked_now_and_then_without_an_alarm() {
    let mut arm = learned("steps", &CAMERAS, &[]);
    let ranges: Vec<_> = arm.motors.iter().map(|motor| motor.range).collect();
    let moves = drive_until_check(&mut arm);
    assert!((8..=12).contains(&moves), "{moves} moves");
    let before = arm.motor_positions().unwrap();
    until(&mut arm, |arm| arm.is_checking());
    assert_eq!(arm.notice.as_deref(), Some(words::CHECKING));
    // The pose on the way is not the one that the user means.
    let add = Command::AddStep {
        name: None,
        tip: false,
    };
    assert!(arm.obey(add).is_err());
    let state = settle(&mut arm);
    assert_eq!((state.start_check, state.notice), (None, None));
    assert_eq!(corrections(&arm, &ranges), vec![0.0; ranges.len()]);
    // It is back where the user left it.
    let after = arm.motor_positions().unwrap();
    for (before, after) in before.iter().zip(&after) {
        assert!((before - after).abs() < 0.01, "{before} {after}");
    }
    // And it does not begin again by itself.
    for _ in 0..50 {
        thread::sleep(CYCLE);
        arm.cycle();
        assert!(arm.check.is_none());
    }
}

#[test]
fn lost_steps_are_found_and_the_count_is_corrected() {
    let mut arm = learned("steps:1:60:1", &CAMERAS, &[]);
    let ranges: Vec<_> = arm.motors.iter().map(|motor| motor.range).collect();
    drive_until_check(&mut arm);
    let state = settle(&mut arm);
    let words = state.notice.unwrap();
    let name = &arm.motors[1].id.0;
    assert!(
        words.contains(&format!("corrected (motor {name})")),
        "{words}"
    );
    assert_eq!(state.start_check, None);
    // The motor stands one group of steps below its count.
    let by = corrections(&arm, &ranges);
    assert!((by[1] + GROUP).abs() < 0.015, "{by:?}");
    for (motor, by) in by.iter().enumerate().filter(|(motor, _)| *motor != 1) {
        assert_eq!(*by, 0.0, "motor {motor}");
    }
    // A second look finds nothing any more.
    arm.obey(Command::CheckStart).unwrap();
    assert_eq!(settle(&mut arm).notice.as_deref(), Some(words::NO_LOSS));
}

#[test]
fn a_motor_that_is_too_far_away_stops_the_machine() {
    // As if the machine had lost many steps: it is 26 degrees from what the pictures showed.
    let mut arm = learned("steps", &CAMERAS, &[0.45]);
    arm.zero.interval.hurry();
    until(&mut arm, |arm| arm.zero.trust != Trust::Sure);
    let state = settle(&mut arm);
    let words = state.notice.unwrap();
    assert!(
        words.contains("lost") || words == words::unseen(),
        "{words}"
    );
    let refused = arm.obey(Command::SetJoint {
        joint: 0,
        position: 0.1,
    });
    assert!(refused.is_err());
}

#[test]
fn a_moved_camera_is_no_lost_step() {
    let mut arm = learned("steps", &["sim:22:25:2-poor", "sim:82:25:2-poor"], &[]);
    arm.zero.interval.hurry();
    until(&mut arm, |arm| arm.is_checking());
    // The cameras are not known as moved yet, and the look itself must notice it.
    let state = settle(&mut arm);
    assert_eq!(state.start_check, None);
    assert!(state.notice.is_some());
    assert_eq!(arm.zero.trust, Trust::Sure);
}

#[test]
fn stop_ends_the_check_at_once_and_it_does_not_begin_again() {
    let mut arm = learned("steps", &CAMERAS, &[]);
    turn(&mut arm, 0, 0.5);
    arm.zero.interval.hurry();
    until(&mut arm, |arm| arm.running == Some(Purpose::Steps));
    for _ in 0..20 {
        thread::sleep(CYCLE);
        arm.cycle();
    }
    arm.obey(Command::Stop).unwrap();
    assert!(arm.check.is_none() && arm.mover.is_resting());
    let stopped = settle(&mut arm);
    assert_eq!(stopped.mode, Mode::Stopped);
    arm.obey(Command::AreaIsClear).unwrap();
    let place = arm.motor_positions().unwrap();
    for _ in 0..50 {
        thread::sleep(CYCLE);
        assert!(!arm.cycle().busy && arm.check.is_none());
    }
    let after = arm.motor_positions().unwrap();
    assert!((place[0] - after[0]).abs() < 1e-3);
}

#[test]
fn a_command_of_the_user_comes_before_the_check() {
    let mut arm = learned("steps", &CAMERAS, &[]);
    arm.zero.interval.hurry();
    until(&mut arm, |arm| arm.check.is_some());
    assert_eq!(arm.notice.as_deref(), Some(words::ANNOUNCED));
    let jog = Command::JogJoint {
        joint: 0,
        speed: 0.5,
    };
    // It never moves by itself while a control is held.
    for _ in 0..40 {
        arm.obey(jog.clone()).unwrap();
        thread::sleep(CYCLE);
        arm.cycle();
        assert!(arm.check.is_none());
    }
    arm.obey(Command::EndJog).unwrap();
    until(&mut arm, |arm| arm.is_checking());
}

#[test]
fn a_locked_machine_begins_no_check() {
    let mut arm = learned("steps", &CAMERAS, &[]);
    arm.obey(Command::Stop).unwrap();
    settle(&mut arm);
    arm.zero.interval.hurry();
    for _ in 0..50 {
        thread::sleep(CYCLE);
        arm.cycle();
        assert!(arm.check.is_none());
    }
}

#[test]
fn a_machine_that_measures_is_never_checked() {
    let mut arm = learned("load", &CAMERAS, &[]);
    arm.zero.interval.hurry();
    for number in 0..12 {
        turn(&mut arm, 0, if number % 2 == 0 { 0.1 } else { -0.1 });
        assert!(arm.check.is_none());
    }
    for _ in 0..50 {
        thread::sleep(CYCLE);
        arm.cycle();
        assert!(arm.check.is_none());
    }
}
