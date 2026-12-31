//! The touches of the table on a simulated arm that stands on a hard table.

use super::{test_arm::*, *};
use crate::helps::{recording::Recording, test_data};
use protocol::{FactShape, FactStatus, Job};
use std::{sync::Arc, thread};

/// A ready arm on a table, with a learned model and the recording of one camera.
fn on_table() -> Arm {
    let (seen, design) = test_data::desktop();
    let knowledge = Knowledge {
        model: Some(design.mechanism),
        learned: true,
        // Nothing but the table is below this height.
        floor: Some(0.08),
        ..Knowledge::default()
    };
    let mut arm = opened("desktop", knowledge, &[], Recorder::off(), true);
    arm.obey(Command::AreaIsClear).unwrap();
    settle(&mut arm);
    arm.helps.recording = Some(Arc::new(Recording {
        seen,
        motors: arm.motors.iter().map(|m| m.id.0.clone()).collect(),
        noise: 0.4,
        views: vec![0],
        unsure: vec![],
        albums: Default::default(),
    }));
    // Enough for a fact, and short.
    arm.touch_contacts = 10;
    arm
}

const TOUCH: Command = Command::TouchTable {
    only_the_table_is_near: true,
};

/// Runs cycles until `done` holds.
fn until(arm: &mut Arm, seconds: u64, done: impl Fn(&ArmState) -> bool) -> ArmState {
    let end = Instant::now() + Duration::from_secs(seconds);
    loop {
        thread::sleep(CYCLE);
        let state = arm.cycle();
        if done(&state) {
            return state;
        }
        assert!(Instant::now() < end, "too slow: {:?}", state.notice);
    }
}

#[test]
fn the_touches_need_the_permission_the_free_height_and_no_boxes() {
    let mut arm = on_table();
    let refused = arm.obey(Command::TouchTable {
        only_the_table_is_near: false,
    });
    assert!(refused.unwrap_err().contains("only the table"));
    arm.knowledge.boxes = vec![[[0.5; 3], [0.6; 3]]];
    assert!(arm.obey(TOUCH).unwrap_err().contains("Boxes"));
    arm.knowledge.boxes.clear();
    arm.knowledge.floor = None;
    assert!(arm.obey(TOUCH).unwrap_err().contains("how low"));
    assert!(arm.learning.is_none() && arm.hello().helps.facts.is_empty());
}

#[test]
fn the_contacts_become_a_fact_that_the_calculation_judges() {
    let mut arm = on_table();
    let mut notice = String::new();
    // On a loaded computer the safety process can find the test silent and stop the machine.
    // That is its duty and not what is tested here, so the run starts again.
    for _ in 0..3 {
        arm.obey(Command::AreaIsClear).unwrap();
        settle(&mut arm);
        arm.obey(TOUCH).unwrap();
        let state = arm.cycle();
        assert_eq!(state.job, Some(Job::TouchTable));
        assert!(arm.obey(TOUCH).is_err(), "one job at a time");
        let state = until(&mut arm, 600, |state| state.job.is_none());
        notice = state.notice.unwrap_or_default();
        if !notice.contains("stopped answering.") {
            break;
        }
        arm = on_table();
    }
    let report = arm.hello().helps;
    let [fact] = &report.facts[..] else {
        panic!("{notice}");
    };
    assert!(
        matches!(fact.fact, FactShape::Table { contacts, .. } if contacts >= 7),
        "{notice}"
    );
    assert!(arm.helps.touched && notice.contains("touched the table"));
    // The machine has now been down at the table, so plans may go there too.
    assert!(
        arm.knowledge.floor.unwrap() < 0.02,
        "{:?}",
        arm.knowledge.floor
    );
    let end = Instant::now() + Duration::from_secs(600);
    while arm.hello().helps.working {
        thread::sleep(CYCLE);
        arm.cycle();
        assert!(Instant::now() < end, "the calculation takes too long");
    }
    let facts = arm.hello().helps.facts;
    assert!(
        facts.iter().all(|f| f.status != FactStatus::Waiting),
        "{facts:?}"
    );
}

#[test]
fn stop_ends_the_touches_at_once_and_changes_nothing() {
    let mut arm = on_table();
    let at = arm.motor_positions().unwrap();
    arm.obey(TOUCH).unwrap();
    until(&mut arm, 120, |_| true);
    let moved = |a: &[f64], b: &[f64]| a.iter().zip(b).any(|(a, b)| (a - b).abs() > 0.05);
    let end = Instant::now() + Duration::from_secs(120);
    while !moved(&at, &arm.motor_positions().unwrap()) {
        thread::sleep(CYCLE);
        arm.cycle();
        assert!(Instant::now() < end, "it never moves");
    }
    arm.obey(Command::Stop).unwrap();
    let state = arm.cycle();
    assert!(state.job.is_none() && state.learning.is_none());
    for _ in 0..25 {
        thread::sleep(CYCLE);
        arm.cycle();
    }
    let still = arm.motor_positions().unwrap();
    for _ in 0..25 {
        thread::sleep(CYCLE);
        arm.cycle();
    }
    assert!(!moved(&still, &arm.motor_positions().unwrap()));
    assert!(arm.hello().helps.facts.is_empty() && !arm.helps.touched);
    // The machine works again after a new confirmation.
    arm.obey(Command::AreaIsClear).unwrap();
    settle(&mut arm);
    arm.obey(Command::SetJoint {
        joint: 0,
        position: 0.2,
    })
    .unwrap();
    // Gears that give way stop a little short of the goal, so the arm does not count as resting.
    until(&mut arm, 60, |state| {
        state.joints[0].is_some_and(|at| (at - 0.2).abs() < 0.03)
    });
}
