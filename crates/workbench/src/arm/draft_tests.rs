//! A draft is for the eye only: it never counts as a learned model.

use super::{test_arm::*, *};
use crate::knowledge::Knowledge;
use std::{fs, path::Path, thread};

/// A machine that is not learned, with a session record in `folder`.
fn unlearned(folder: &Path) -> Arm {
    let name = "desktop";
    let cameras = ["sim:front"];
    let off = with_knowledge(name, Knowledge::default(), &cameras, Recorder::off());
    let infos = off.views.clone();
    let recorder = Recorder::start(folder, &infos, &off.bus).unwrap();
    with_knowledge(name, Knowledge::default(), &cameras, recorder)
}

fn a_draft() -> Mechanism {
    let design = sim::design_by_name("desktop").unwrap();
    let mut model = design.mechanism.clone();
    let eye = [0.9, -0.5, 0.6].into();
    let target = [0.0, 0.0, 0.25].into();
    let camera = sim::webcam("front", eye, target, 60.0, [640, 480]);
    model.cameras = vec![camera];
    model
}

fn every_text_under(folder: &Path) -> String {
    let mut text = String::new();
    for entry in fs::read_dir(folder).unwrap() {
        let path = entry.unwrap().path();
        if path.is_dir() {
            text.push_str(&every_text_under(&path));
        } else {
            text.push_str(&String::from_utf8_lossy(&fs::read(path).unwrap()));
        }
    }
    text
}

#[test]
fn a_draft_is_not_a_model_and_nothing_moves_or_saves_with_it() {
    let folder = std::env::temp_dir().join(format!("ke-draft-test-{}", std::process::id()));
    let _ = fs::remove_dir_all(&folder);
    let mut arm = unlearned(&folder);
    arm.obey(Command::AreaIsClear).unwrap();
    settle(&mut arm);
    let before = arm.motor_positions().unwrap();
    arm.drafts.offer(a_draft());
    let state = arm.cycle();

    let draft = state.draft.expect("the draft is shown");
    assert_eq!(draft.joints.len(), a_draft().joints.len());
    assert!(draft.skeletons.iter().any(|lines| !lines.is_empty()));
    let message = arm.take_draft().unwrap();
    assert!(message.model.is_some());

    let hello = arm.hello();
    assert!(hello.model.is_none() && !hello.learned && hello.measurable.is_empty());
    assert!(state.joints.is_empty() && state.skeletons.is_empty());
    assert!(state.tips.is_empty() && state.tip.is_none());
    let joints = [0, 1];
    for command in [
        Command::SetJoint {
            joint: 0,
            position: 0.3,
        },
        Command::Click {
            camera: 0,
            at: [0.5, 0.5],
            tip: None,
        },
        Command::MoveTip {
            place: [0.2, 0.0, 0.2],
            tip: None,
        },
        Command::JogJoint {
            joint: 0,
            speed: 0.2,
        },
        Command::Gripper { open: true },
        Command::SetLength {
            joints,
            millimeters: 100.0,
        },
        Command::SetGripper {
            joint: Some(0),
            open: 0.1,
            closed: 0.0,
        },
        Command::AddStep {
            name: None,
            tip: false,
        },
        Command::CheckSequence,
        Command::RunSequence {
            area_is_clear: true,
        },
    ] {
        let shown = format!("{command:?}");
        let answer = arm.obey(command);
        let state = arm.cycle();
        assert!(answer.is_err() || !state.busy, "{shown} was accepted");
        assert!(arm.knowledge.model.is_none());
    }
    thread::sleep(CYCLE * 5);
    settle(&mut arm);
    for (at, from) in arm.motor_positions().unwrap().iter().zip(&before) {
        assert!((at - from).abs() < SAME_POSE, "a motor moved");
    }
    drop(arm);
    let record = every_text_under(&folder);
    assert!(record.contains("motors"), "the record was written");
    assert!(!record.contains("link 1") && !record.contains("estimator"));
    fs::remove_dir_all(folder).unwrap();
}

#[test]
fn a_stop_takes_the_draft_away() {
    let folder = std::env::temp_dir().join(format!("ke-draft-stop-{}", std::process::id()));
    let _ = fs::remove_dir_all(&folder);
    let mut arm = unlearned(&folder);
    arm.drafts.offer(a_draft());
    arm.cycle();
    assert!(arm.take_draft().unwrap().model.is_some());
    arm.obey(Command::Stop).unwrap();
    assert!(arm.cycle().draft.is_none());
    assert!(arm.take_draft().unwrap().model.is_none());
    fs::remove_dir_all(folder).unwrap();
}
