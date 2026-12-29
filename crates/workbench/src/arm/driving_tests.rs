//! Machines that do not turn one joint with each motor, moved through the safety
//! process with their true models.

use super::{test_arm::*, *};
use std::thread;

fn ready(name: &str) -> Arm {
    let (mut arm, _) = known(name);
    arm.obey(Command::AreaIsClear).unwrap();
    settle(&mut arm);
    arm
}

fn set(arm: &mut Arm, joint: usize, position: f64) -> ArmState {
    arm.obey(Command::SetJoint { joint, position }).unwrap();
    settle(arm)
}

fn joint(state: &ArmState, joint: usize) -> f64 {
    state.joints[joint].unwrap()
}

fn motor(state: &ArmState, motor: usize) -> f64 {
    state.motors[motor].position.unwrap()
}

/// Runs until the arm rests, and gives the fastest motor speed on the way.
fn fastest(arm: &mut Arm) -> (f64, ArmState) {
    let (mut most, mut resting) = (0.0_f64, 0);
    for _ in 0..1500 {
        thread::sleep(CYCLE);
        let state = arm.cycle();
        let speeds = state.motors.iter().filter_map(|motor| motor.velocity);
        most = speeds.fold(most, |most, speed| most.max(speed.abs()));
        resting = if state.busy { 0 } else { resting + 1 };
        if resting > 15 {
            return (most, state);
        }
    }
    panic!("the arm never rests");
}

#[test]
fn two_jaws_of_one_motor_move_together_and_the_idle_motor_rests() {
    let mut arm = ready("unit-7");
    let state = set(&mut arm, 0, 0.015);
    assert!(
        (joint(&state, 0) - 0.015).abs() < 1e-4,
        "{:?}",
        state.joints
    );
    assert!(
        (joint(&state, 1) + 0.015).abs() < 1e-4,
        "{:?}",
        state.joints
    );
    // The other jaw leads as well, and the roller turns by itself.
    let state = set(&mut arm, 1, 0.01);
    assert!((joint(&state, 0) + 0.01).abs() < 1e-4, "{:?}", state.joints);
    let state = set(&mut arm, 2, 1.0);
    assert!((joint(&state, 2) - 1.0).abs() < 0.01, "{:?}", state.joints);
    assert!((joint(&state, 1) - 0.01).abs() < 1e-4, "{:?}", state.joints);
    // A goal past the stop ends at the range.
    let state = set(&mut arm, 0, 1.0);
    assert!(
        (joint(&state, 0) - 0.022).abs() < 1e-4,
        "{:?}",
        state.joints
    );
    assert_eq!(motor(&state, 2), 0.0);
    assert_eq!(state.notice, None);
}

#[test]
fn a_held_control_keeps_the_speed_of_the_motor_and_stop_ends_it() {
    let mut arm = ready("unit-7");
    let before = arm.cycle();
    for _ in 0..50 {
        arm.obey(Command::JogJoint {
            joint: 1,
            speed: 1.0,
        })
        .unwrap();
        thread::sleep(CYCLE);
        arm.cycle();
    }
    let held = arm.cycle();
    let way = joint(&held, 1) - joint(&before, 1);
    // One second at half a radian per second of the motor is 5 mm, less the start.
    assert!(way > 0.002 && way < 0.009, "{way}");
    assert!((joint(&held, 0) + joint(&held, 1)).abs() < 1e-4);
    arm.obey(Command::EndJog).unwrap();
    settle(&mut arm);

    arm.obey(Command::SetJoint {
        joint: 0,
        position: 0.02,
    })
    .unwrap();
    for _ in 0..10 {
        thread::sleep(CYCLE);
        arm.cycle();
    }
    arm.obey(Command::Stop).unwrap();
    let stopped = settle(&mut arm);
    assert!(joint(&stopped, 0) < 0.019, "{:?}", stopped.joints);
    assert_eq!(motor(&stopped, 2), 0.0);
}

#[test]
fn a_sequence_runs_with_every_motor_inside_its_speed() {
    for (name, led, places) in [
        ("unit-7", 0, [0.018, -0.018]),
        ("fourbar:1", 0, [0.7, -0.5]),
    ] {
        let mut arm = ready(name);
        for place in places {
            set(&mut arm, led, place);
            let add = Command::AddStep {
                name: None,
                tip: false,
            };
            arm.obey(add).unwrap();
        }
        arm.obey(Command::RunSequence {
            area_is_clear: true,
        })
        .unwrap();
        let (speed, state) = fastest(&mut arm);
        assert_eq!(state.notice, None, "{name}");
        assert!(speed > 0.3 && speed < 1.0, "{name}: {speed} rad/s");
        let off = (joint(&state, led) - places[1]).abs();
        assert!(off < places[1].abs() * 0.03, "{name}: {:?}", state.joints);
    }
}
