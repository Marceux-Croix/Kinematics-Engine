//! The helps on a simulated arm: commands, refusals, the way back and Stop.

use super::{test_arm::*, *};
use crate::helps::{recording::Recording, store::Keeper};
use estimator::{Observations, Track};
use mechanism::Learned;
use protocol::{FactShape, Relation, Step as Advised};
use std::{sync::Arc, thread};

fn ready() -> Arm {
    let (mut arm, _) = known("desktop");
    arm.obey(Command::AreaIsClear).unwrap();
    settle(&mut arm);
    arm
}

/// A recording of the motors of the arm, whose start position is where they stand now.
fn record(arm: &mut Arm) {
    let positions = arm.motor_positions().unwrap();
    let motors = arm.motors.iter().map(|m| m.id.0.clone()).collect();
    arm.helps.recording = Some(Arc::new(Recording {
        seen: Observations {
            picture_sizes: vec![[640.0, 480.0]],
            motors: vec![positions],
            tracks: vec![Track::new(0, vec![None])],
        },
        motors,
        noise: 0.4,
        views: vec![0],
        unsure: vec![],
        albums: Default::default(),
    }));
}

#[test]
fn a_model_without_a_recording_refuses_the_helps_but_keeps_the_size_command() {
    let mut arm = ready();
    assert!(!arm.hello().helps.available);
    let refused = arm.obey(Command::LookAtJoint { joint: 0 }).unwrap_err();
    assert!(refused.contains("recording"), "{refused}");
    let (pair, _) = arm.knowledge.model.as_ref().unwrap().measurable_distances()[0];
    arm.obey(Command::SetLength {
        joints: pair.map(|j| j.0),
        millimeters: 100.0,
    })
    .unwrap();
    assert!(arm.helps.facts.is_empty());
    assert!(arm.hello().model.unwrap().millimeters_per_unit.is_some());
}

#[test]
fn facts_are_checked_listed_and_removed() {
    let mut arm = ready();
    record(&mut arm);
    let add = |joints| Command::AddRelation {
        joints,
        relation: Relation::Parallel,
        tolerance: None,
    };
    assert!(arm.obey(add([0, 0])).is_err());
    assert!(arm.obey(add([0, 99])).is_err());
    arm.obey(add([1, 2])).unwrap();
    let touch = |mark| Command::AddTouch {
        joint: 2,
        mark,
        error: None,
    };
    arm.obey(touch(None)).unwrap();
    arm.obey(touch(Some(2))).unwrap();
    let (pair, _) = arm.knowledge.model.as_ref().unwrap().measurable_distances()[0];
    arm.obey(Command::SetLength {
        joints: pair.map(|j| j.0),
        millimeters: 100.0,
    })
    .unwrap();
    let report = arm.hello().helps;
    assert!(report.available && report.working);
    let shapes: Vec<_> = report.facts.iter().map(|f| f.fact.clone()).collect();
    assert!(matches!(shapes[1], FactShape::Mark { touches: 2, .. }));
    assert!(matches!(shapes[2], FactShape::Length { error: 1.0, .. }));
    arm.obey(Command::RemoveFact { id: 1 }).unwrap();
    assert!(arm.obey(Command::RemoveFact { id: 1 }).is_err());
    assert_eq!(arm.hello().helps.facts.len(), 2);
}

#[test]
fn a_look_needs_the_confirmation_and_goes_back_first_and_stop_ends_it() {
    let (mut arm, _) = known("desktop");
    record(&mut arm);
    let look = Command::LookAtJoint { joint: 1 };
    assert_eq!(arm.obey(look.clone()), Err(LOCKED.to_string()));
    arm.obey(Command::AreaIsClear).unwrap();
    settle(&mut arm);
    let model = arm.knowledge.model.as_mut().unwrap();
    let axis = model.joints[1].axis.value;
    model.joints[1].axis = Learned::unknown(axis, "not seen");
    assert!(matches!(
        arm.hello().helps.advice.step,
        Advised::LookAtJoint { joint: 1 }
    ));
    arm.obey(Command::SetJoint {
        joint: 0,
        position: 0.3,
    })
    .unwrap();
    settle(&mut arm);
    arm.obey(look).unwrap();
    // The machine first goes back, and only then does the look start.
    assert!(arm.learning.is_none());
    for _ in 0..1000 {
        thread::sleep(CYCLE);
        if arm.cycle().learning.is_some() {
            break;
        }
    }
    let state = arm.cycle();
    assert!(state.learning.is_some(), "{:?}", state.notice);
    assert!(state.joints[0].unwrap().abs() < 0.02, "{:?}", state.joints);
    assert!(arm.obey(Command::RemoveFact { id: 1 }).is_err());
    arm.obey(Command::Stop).unwrap();
    assert!(arm.cycle().learning.is_none() && arm.helps.looking.is_none());
}

#[test]
fn a_stop_on_the_way_back_drops_the_look() {
    let mut arm = ready();
    record(&mut arm);
    arm.obey(Command::SetJoint {
        joint: 0,
        position: 0.3,
    })
    .unwrap();
    settle(&mut arm);
    arm.obey(Command::LookAtJoint { joint: 0 }).unwrap();
    arm.obey(Command::Stop).unwrap();
    assert!(settle(&mut arm).learning.is_none());
    assert!(arm.helps.returning.is_none());
}

#[test]
fn a_box_in_the_way_back_refuses_the_look_with_a_reason() {
    let mut arm = ready();
    record(&mut arm);
    arm.obey(Command::SetJoint {
        joint: 1,
        position: 0.4,
    })
    .unwrap();
    settle(&mut arm);
    // A box that holds the whole machine leaves no free way.
    arm.knowledge.boxes = vec![[[-5.0; 3], [5.0; 3]]];
    arm.obey(Command::LookAtJoint { joint: 1 }).unwrap();
    let state = settle(&mut arm);
    assert!(state.learning.is_none() && arm.helps.returning.is_none());
    // The reason comes from the planner and not from a stop.
    let notice = state.notice.unwrap_or_default();
    assert!(state.mode == Mode::Ready && !notice.is_empty(), "{notice}");
}

#[test]
fn a_restart_has_the_model_and_the_facts_again() {
    let folder = std::env::temp_dir().join(format!("kept-arm-{}", std::process::id()));
    let path = folder.join("machine.json");
    let _ = std::fs::remove_dir_all(&folder);
    let mut arm = ready();
    record(&mut arm);
    arm.helps.keeper = Some(Keeper::start(path.clone()));
    arm.obey(Command::AddRelation {
        joints: [1, 2],
        relation: Relation::Parallel,
        tolerance: None,
    })
    .unwrap();
    arm.cycle();
    arm.helps.keeper.take().unwrap().finish();
    let mut again = with_knowledge("desktop", Knowledge::default(), &[], Recorder::off());
    again.keep_in(path);
    let hello = again.hello();
    assert!(hello.learned && hello.helps.available);
    assert_eq!(hello.helps.facts.len(), 1);
    let _ = std::fs::remove_dir_all(&folder);
}
