//! A saved model of a simulated machine with steppers: it is driven only after the pictures or a
//! person have shown that the machine stands at the start position.

use super::{start_pictures::start_look, test_arm::*, *};
use crate::{
    helps::store::Kept,
    zero::{Trust, words},
};
use learner::StartLook;
use std::{sync::Arc, thread};

pub const CAMERAS: [&str; 2] = ["sim:20:25:2-poor", "sim:80:25:2-poor"];
/// These cameras see all joints of it well.
const MACHINE: &str = "so101";

/// A new start of the program with a saved model. `readings` is what the motors report, and
/// `shift` how far the counts of the saved model were ahead of those now.
fn restarted(readings: &str, cameras: &[&str], look: Option<StartLook>, shift: f64) -> Arm {
    restarted_as(MACHINE, readings, cameras, look, shift)
}

/// The same for the machine with this name.
fn restarted_as(
    name: &str,
    readings: &str,
    cameras: &[&str],
    look: Option<StartLook>,
    shift: f64,
) -> Arm {
    let mut arm = simulated(
        name,
        Knowledge::default(),
        cameras,
        Recorder::off(),
        false,
        Some(readings),
    );
    let model = sim::design_by_name(name).unwrap().mechanism;
    let mut kept = Kept::new(&model).unwrap();
    let positions = arm.motor_positions().unwrap();
    kept.reference = positions.iter().map(|at| at + shift).collect();
    kept.start_look = look.map(Arc::new);
    // Through the text of the file, as after a real start.
    let text = serde_json::to_string(&kept).unwrap();
    let folder = std::env::temp_dir().join(format!(
        "ke-zero-{}-{:?}",
        std::process::id(),
        thread::current().id()
    ));
    std::fs::create_dir_all(&folder).unwrap();
    let path = folder.join("machine.json");
    std::fs::write(&path, text).unwrap();
    arm.keep_in(path);
    std::fs::remove_dir_all(folder).unwrap();
    arm.obey(Command::AreaIsClear).unwrap();
    while arm.mode != Mode::Ready {
        thread::sleep(CYCLE);
        arm.cycle();
    }
    arm
}

fn turn(joint: usize, position: f64) -> Command {
    Command::SetJoint { joint, position }
}

/// Every command that would move the machine with the model, or keep where it stands.
fn drives() -> Vec<Command> {
    vec![
        turn(0, 0.2),
        Command::JogJoint {
            joint: 0,
            speed: 1.0,
        },
        Command::JogTip {
            direction: [0.0, 0.0, 1.0],
            tip: None,
        },
        Command::MoveTip {
            place: [0.2, 0.0, 0.3],
            tip: None,
        },
        Command::RunSequence {
            area_is_clear: true,
        },
        Command::Guide,
        Command::LookAgain,
        Command::LookAtJoint { joint: 0 },
        Command::TouchTable {
            only_the_table_is_near: true,
        },
        Command::WeighParts {
            area_is_clear: true,
            known_grams: None,
        },
        Command::AddStep {
            name: None,
            tip: false,
        },
    ]
}

fn assert_nothing_drives(arm: &mut Arm) {
    let before = arm.motor_positions().unwrap();
    let why = arm.zero.may_drive().unwrap_err();
    for command in drives() {
        assert_eq!(arm.obey(command.clone()), Err(why.clone()), "{command:?}");
    }
    let state = settle(arm);
    assert_eq!(state.start_check.unwrap().why, why);
    let after = arm.motor_positions().unwrap();
    let moved = before.iter().zip(&after).any(|(a, b)| (a - b).abs() > 1e-3);
    assert!(!moved, "{before:?} {after:?}");
}

fn confirm() -> Command {
    Command::StandsAtStart {
        it_stands_there: true,
    }
}

#[test]
fn a_right_start_position_is_accepted_although_the_counts_began_again() {
    let look = start_look(MACHINE, &CAMERAS, &[]);
    let mut arm = restarted("steps", &CAMERAS, Some(look), 0.3);
    assert!(arm.cycle().start_check.unwrap().looks);
    assert_nothing_drives_yet(&mut arm);
    let state = settle(&mut arm);
    assert_eq!(state.start_check, None, "{:?}", arm.zero.trust);
    assert_eq!(state.notice.as_deref(), Some(words::SURE));
    // The motors now say what the saved model expects.
    let positions = arm.motor_positions().unwrap();
    for (now, saved) in positions.iter().zip(&arm.knowledge.reference) {
        assert!((now - saved).abs() < 0.01, "{now} {saved}");
    }
    let before = state.joints[0].unwrap();
    arm.obey(turn(0, before + 0.2)).unwrap();
    let state = settle(&mut arm);
    assert!((state.joints[0].unwrap() - before - 0.2).abs() < 0.01);
}

fn assert_nothing_drives_yet(arm: &mut Arm) {
    for command in drives() {
        assert!(arm.obey(command.clone()).is_err(), "{command:?}");
    }
}

#[test]
fn a_wrong_start_position_is_refused_and_nobody_can_confirm_it() {
    // The machine stands 11 degrees from the start position of the learning at one joint.
    let look = start_look(MACHINE, &CAMERAS, &[0.0, 0.2]);
    let mut arm = restarted("steps", &CAMERAS, Some(look), 0.0);
    settle(&mut arm);
    assert!(matches!(arm.zero.trust, Trust::Unknown(_)));
    assert_nothing_drives(&mut arm);
    for command in [confirm(), Command::CheckStart] {
        arm.obey(command).unwrap();
        settle(&mut arm);
        assert!(matches!(arm.zero.trust, Trust::Unknown(_)));
    }
    // A new learning run needs no start position.
    arm.obey(Command::Learn).unwrap();
    arm.obey(Command::Stop).unwrap();
}

#[test]
fn from_nearby_the_machine_goes_to_its_start_position_only_when_asked() {
    let look = start_look(MACHINE, &CAMERAS, &[0.05, 0.0]);
    let mut arm = restarted("steps", &CAMERAS, Some(look), 0.0);
    // The saved counts belong to the start position, and the machine stands beside it.
    settle(&mut arm);
    assert!(
        matches!(arm.zero.trust, Trust::Doubtful(_)),
        "{:?}",
        arm.zero.trust
    );
    assert_nothing_drives(&mut arm);
    arm.obey(Command::CheckStart).unwrap();
    let state = settle(&mut arm);
    assert_eq!(state.start_check, None, "{:?}", state.notice);
    let positions = arm.motor_positions().unwrap();
    for (now, saved) in positions.iter().zip(&arm.knowledge.reference) {
        assert!((now - saved).abs() < 0.01, "{now} {saved}");
    }
}

#[test]
fn a_moved_camera_confirms_nothing_but_a_person_can() {
    let look = start_look(MACHINE, &["sim:20:25:2-poor"], &[]);
    let mut arm = restarted("steps", &["sim:22:25:2-poor"], Some(look), 0.0);
    settle(&mut arm);
    assert_eq!(arm.zero.trust, Trust::Unknown(words::cameras_moved()));
    assert_nothing_drives(&mut arm);
    arm.obey(confirm()).unwrap();
    let state = settle(&mut arm);
    assert_eq!(state.start_check, None);
    assert_eq!(state.notice.as_deref(), Some(words::CONFIRMED));
}

#[test]
fn an_old_file_loads_and_needs_a_person() {
    let mut arm = restarted("steps", &CAMERAS, None, 0.3);
    assert!(arm.knowledge.learned && arm.knowledge.model.is_some());
    assert_eq!(arm.zero.trust, Trust::Unknown(words::NO_PICTURES.into()));
    assert_nothing_drives(&mut arm);
    assert!(arm.obey(Command::CheckStart).is_err());
    let not_said = Command::StandsAtStart {
        it_stands_there: false,
    };
    assert!(arm.obey(not_said).is_err());
    arm.obey(confirm()).unwrap();
    assert_eq!(arm.zero.trust, Trust::Sure);
    let positions = arm.motor_positions().unwrap();
    for (now, saved) in positions.iter().zip(&arm.knowledge.reference) {
        assert!((now - saved).abs() < 1e-9, "{now} {saved}");
    }
    arm.obey(turn(0, 0.1)).unwrap();
}

#[test]
fn a_machine_that_measures_drives_at_once_with_a_saved_model() {
    let mut arm = restarted("load", &CAMERAS, None, 0.0);
    let state = settle(&mut arm);
    assert_eq!(state.start_check, None);
    let text = serde_json::to_string(&state).unwrap();
    assert!(!text.contains("start_check"));
    for command in [Command::CheckStart, confirm()] {
        assert!(arm.obey(command).is_err());
    }
    arm.obey(turn(0, 0.2)).unwrap();
    let state = settle(&mut arm);
    assert!((state.joints[0].unwrap() - 0.2).abs() < 0.02);
}

#[test]
fn a_count_that_begins_again_ends_the_trust_and_the_motion() {
    let mut arm = restarted("steps", &CAMERAS, None, 0.0);
    arm.obey(confirm()).unwrap();
    settle(&mut arm);
    arm.obey(turn(0, 0.4)).unwrap();
    for _ in 0..5 {
        thread::sleep(CYCLE);
        arm.cycle();
    }
    assert!(!arm.mover.is_resting());
    // The controller of the motor got its power back and counts from another number.
    let motor = arm.motors[1].id.clone();
    arm.bus.correct_count(&motor, 0.7).unwrap();
    // The next reading of the motor shows it.
    for _ in 0..5 {
        thread::sleep(CYCLE);
        arm.cycle();
    }
    assert_eq!(arm.zero.trust, Trust::Unknown(words::POWER_LOST.into()));
    assert!(arm.mover.is_resting());
    // It holds where it is, and does not go on to the last goal.
    let here = arm.motor_positions().unwrap()[0];
    settle(&mut arm);
    let rest = arm.motor_positions().unwrap()[0];
    assert!((here - rest).abs() < 0.02, "{here} {rest}");
    assert_nothing_drives(&mut arm);
}

/// The pictures often show the last part of an arm too poorly.
#[test]
fn a_motor_that_the_pictures_do_not_show_needs_a_person() {
    // The last joint of this machine moves no point of the pictures.
    let name = "random:3:4";
    let look = start_look(name, &CAMERAS, &[]);
    let mut arm = restarted_as(name, "steps", &CAMERAS, Some(look), 0.3);
    settle(&mut arm);
    let why = words::hidden(&[3], &arm.looked_names());
    assert_eq!(arm.zero.trust, Trust::Unknown(why));
    assert_nothing_drives(&mut arm);
    arm.obey(confirm()).unwrap();
    assert_eq!(settle(&mut arm).start_check, None);
}
