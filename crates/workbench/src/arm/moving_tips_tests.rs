//! The arm with a known model of a simulated machine, moved through the safety
//! process.

use super::*;
use crate::{devices, following::Following};
use motion::find_tips;
use sequence::TipTarget;
use std::thread;

/// Starts the workbench's arm on a simulated machine, as if it had learned it.
fn known(name: &str) -> (Arm, sim::ArmDesign) {
    let design = sim::design_by_name(name).unwrap();
    let motors = format!("sim:{name}");
    let folder = std::env::temp_dir().join("ke-tips-test");
    let devices = devices::open(devices::Choice {
        motors: &motors,
        cameras: &[],
        plugins: &folder,
        allowed: &[],
        sim_shape: None,
    })
    .unwrap();
    let knowledge = Knowledge {
        model: Some(design.mechanism.clone()),
        learned: true,
        ..Knowledge::default()
    };
    let arm = Arm::new(Parts {
        bus: devices.motors,
        cameras: vec![],
        knowledge,
        recorder: Recorder::off(),
        desk: Desk::new(folder.clone()),
        plugins: PluginDesk::new(&folder, folder.clone(), vec![]),
        following: Following::new(folder),
        record_pictures: false,
        hand: None,
    })
    .unwrap();
    (arm, design)
}

/// Runs cycles until the arm rests again.
fn settle(arm: &mut Arm) -> ArmState {
    let mut resting = 0;
    for _ in 0..600 {
        thread::sleep(CYCLE);
        let state = arm.cycle();
        resting = if state.busy { 0 } else { resting + 1 };
        if resting > 15 {
            return state;
        }
    }
    panic!("the arm never rests");
}

#[test]
fn two_tips_move_to_their_places_together() {
    let (mut arm, design) = known("leap");
    arm.obey(Command::AreaIsClear).unwrap();
    let before = settle(&mut arm);
    assert_eq!(before.tips.len(), 4);
    let tips = find_tips(&design.mechanism);
    let mut pose = design.start.clone();
    pose[0] += 0.3;
    pose[4] += 0.3;
    let targets: Vec<TipTarget> = [0, 1]
        .map(|tip| TipTarget {
            tip,
            place: tips[tip]
                .place(&design.mechanism, &pose)
                .unwrap()
                .coords
                .into(),
        })
        .into();
    arm.obey(Command::MoveTips {
        targets: targets.clone(),
    })
    .unwrap();
    let after = settle(&mut arm);
    assert_eq!(after.notice, None);
    for target in targets {
        let off = after.tips[target.tip]
            .place
            .iter()
            .zip(target.place)
            .map(|(a, b)| (a - b).powi(2));
        assert!(off.sum::<f64>().sqrt() < 0.003, "tip {}", target.tip);
    }
}

#[test]
fn the_passive_joints_of_a_loop_are_reported_and_follow() {
    let (mut arm, design) = known("fourbar:1");
    arm.obey(Command::AreaIsClear).unwrap();
    settle(&mut arm);
    arm.obey(Command::SetJoint {
        joint: 0,
        position: 0.8,
    })
    .unwrap();
    let after = settle(&mut arm);
    let sim::Coupling::Linked(linkage) = &design.coupling else {
        panic!("a four-bar is linked");
    };
    let joints: Vec<f64> = after.joints.iter().map(|joint| joint.unwrap()).collect();
    for (found, wanted) in joints.iter().zip(linkage.joints(&[joints[0]])) {
        assert!((found - wanted).abs() < 1e-6, "{joints:?}");
    }
    assert!((joints[0] - 0.8).abs() < 0.02, "{joints:?}");
    // A passive joint takes no goal of its own.
    arm.obey(Command::SetJoint {
        joint: 1,
        position: 0.0,
    })
    .unwrap();
    let still = settle(&mut arm).joints[1].unwrap();
    assert!((still - joints[1]).abs() < 1e-3, "it moved to {still}");
}
