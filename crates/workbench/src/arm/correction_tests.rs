//! A model that is a little off, seen by two poor webcams, moved through the safety
//! process.

use super::{correction::may_have_lost_steps, test_arm::*, *};
use crate::correcting::{NO_HELP, Next};
use crate::learned_like::{Aim, Trial};
use motion::find_tips;
use std::thread;

const CAMERAS: [&str; 2] = ["sim:20:25:2-poor", "sim:80:25:2-poor"];

fn watched(name: &str) -> (Arm, Trial) {
    let mut trial = Trial::new(name);
    let mut arm = started(name, trial.model.clone(), &CAMERAS);
    arm.obey(Command::AreaIsClear).unwrap();
    settle(&mut arm);
    arm.knowledge.reference = arm.motor_positions().unwrap();
    arm.watch.learned(std::mem::take(&mut trial.first));
    (arm, trial)
}

fn mean(errors: Vec<f64>) -> f64 {
    errors.iter().sum::<f64>() / errors.len() as f64
}

fn move_to(arm: &mut Arm, aim: &Aim) -> ArmState {
    let place = aim[0].1.coords.into();
    arm.obey(Command::MoveTip { place, tip: None }).unwrap();
    settle(arm)
}

fn joints(state: &ArmState) -> Vec<f64> {
    state.joints.iter().map(|j| j.unwrap()).collect()
}

/// Moves to a target. The joints when the arm first arrived, and at the end.
fn before_and_after(arm: &mut Arm, aim: &Aim) -> [Vec<f64>; 2] {
    let place = aim[0].1.coords.into();
    arm.obey(Command::MoveTip { place, tip: None }).unwrap();
    for _ in 0..1500 {
        thread::sleep(CYCLE);
        let state = arm.cycle();
        if arm.correction.is_some() {
            return [joints(&state), joints(&settle(arm))];
        }
    }
    panic!("the arm never looked");
}

/// On the small SO-101, the look finds too few points at half of the targets, so three of
/// them would test nothing.
#[test]
fn the_tip_comes_nearer_to_a_place_that_the_user_names() {
    let (mut arm, mut trial) = watched("cr10+gripper");
    let (mut planned, mut reached) = (vec![], vec![]);
    for (aim, _) in trial.targets(3) {
        let [first, last] = before_and_after(&mut arm, &aim);
        planned.push(mean(trial.errors(&first, &aim)));
        reached.push(mean(trial.errors(&last, &aim)));
    }
    println!("first {planned:.2?} mm, corrected {reached:.2?} mm");
    assert!(mean(reached) < mean(planned));
}

#[test]
fn stop_ends_the_correction_and_a_sequence_goes_on_after_it() {
    let (mut arm, mut trial) = watched("so101");
    let targets = trial.targets(2);
    // Save both places as steps, then run them.
    for (aim, _) in &targets {
        move_to(&mut arm, aim);
        let add = Command::AddStep {
            name: None,
            tip: true,
        };
        arm.obey(add).unwrap();
    }
    arm.obey(Command::RunSequence {
        area_is_clear: true,
    })
    .unwrap();
    let after = settle(&mut arm);
    assert!(after.running.is_none() && arm.correction.is_none());
    let tip = find_tips(&trial.model)[0];
    let last = tip.place(&trial.model, &joints(&after)).unwrap();
    assert!(
        (last - targets[1].0[0].1).norm() < 0.02,
        "the last step ran"
    );

    let place = targets[0].0[0].1.coords.into();
    arm.obey(Command::MoveTip { place, tip: None }).unwrap();
    for _ in 0..1500 {
        thread::sleep(CYCLE);
        arm.cycle();
        if arm.correction.is_some() {
            break;
        }
    }
    assert!(arm.correction.is_some(), "it never looked");
    arm.obey(Command::Stop).unwrap();
    assert!(settle(&mut arm).running.is_none() && arm.correction.is_none());
}

#[test]
fn a_tip_that_stays_off_its_place_means_lost_steps_only_where_a_motor_counts() {
    let motor = |counts_position| MotorInfo {
        id: MotorId("1".into()),
        model: "test".into(),
        range: [-1.0, 1.0],
        max_speed: 1.0,
        reports_position: true,
        counts_position,
        reports_load: false,
    };
    let off = Next::Keep(Some(NO_HELP));
    assert!(may_have_lost_steps(&off, &[motor(false), motor(true)]));
    assert!(!may_have_lost_steps(&off, &[motor(false)]));
    for good in [Next::Keep(None), Next::Move(vec![0.1])] {
        assert!(!may_have_lost_steps(&good, &[motor(true)]));
    }
}
