//! Plans sequences for the simulated arm.

use motion::{ContactChecker, Pace, Surroundings, find_tip};
use sequence::*;
use sim::desktop_arm;
use std::time::Duration;

fn step(name: &str, action: Action) -> Step {
    Step {
        name: name.into(),
        action,
    }
}

fn pose(positions: [f64; 6]) -> Action {
    let named = positions.iter().enumerate();
    Action::Pose {
        motors: named.map(|(i, p)| ((i + 1).to_string(), *p)).collect(),
    }
}

fn sequence(steps: Vec<Step>) -> Sequence {
    Sequence {
        name: "test".into(),
        model: fingerprint(&desktop_arm().mechanism),
        steps,
    }
}

const START: [f64; 6] = [0.0, 0.5, 0.5, 0.0, 0.0, 0.0];

fn planned(sequence: &Sequence) -> Result<Vec<Leg>, Problem> {
    let model = desktop_arm().mechanism;
    let around = Surroundings {
        blocks: vec![],
        table: Some(0.0),
    };
    let checker = ContactChecker::new(&model, &around, 0.003);
    let stage = Stage {
        model: &model,
        checker: &checker,
        pace: Pace::default(),
    };
    plan(sequence, &stage, &START)
}

#[test]
fn a_file_comes_back_unchanged() {
    let steps = vec![
        step("over the box", pose([0.1, 0.2, 0.3, 0.0, 0.0, 0.0])),
        step(
            "down",
            Action::Tip {
                place: [0.1, 0.2, 0.3],
            },
        ),
        step("grab", Action::Gripper { open: false }),
        step("rest", Action::Wait { seconds: 1.5 }),
        step("again", Action::Repeat { last: 2, times: 3 }),
    ];
    let before = sequence(steps);
    assert_eq!(from_json(&to_json(&before).unwrap()).unwrap(), before);
    let newer = to_json(&before)
        .unwrap()
        .replace("\"version\": 1", "\"version\": 9");
    assert!(matches!(from_json(&newer), Err(FormatError::Version(9))));
}

#[test]
fn steps_follow_each_other_and_repeat() {
    let steps = vec![
        step("a", pose([0.4, -0.3, 0.6, 0.0, 0.2, 0.0])),
        step("b", pose([-0.4, -0.3, 0.6, 0.0, 0.2, 0.0])),
        step("pause", Action::Wait { seconds: 0.5 }),
        step("again", Action::Repeat { last: 3, times: 2 }),
    ];
    let legs = planned(&sequence(steps)).unwrap();
    let order: Vec<usize> = legs.iter().map(|leg| leg.step).collect();
    assert_eq!(order, [0, 1, 2, 0, 1, 2, 0, 1, 2]);
    let mut present = START.to_vec();
    for leg in legs {
        if let Move::Follow(trajectory) = leg.action {
            let start = trajectory.at(Duration::ZERO);
            for (a, b) in start.iter().zip(&present) {
                assert!((a - b).abs() < 1e-9, "a leg starts where none ended");
            }
            present = trajectory.at(trajectory.duration());
        }
    }
}

#[test]
fn a_step_that_is_not_possible_is_named() {
    let far = Action::Tip {
        place: [2.0, 0.0, 0.3],
    };
    let no_gripper = Action::Gripper { open: true };
    let too_many = Action::Repeat { last: 5, times: 1 };
    let into_table = pose([0.0, -1.4, 1.6, 0.0, 0.0, 0.0]);
    let too_long = Action::Wait { seconds: f64::NAN };
    for action in [far, no_gripper, too_many, into_table, too_long] {
        let steps = vec![
            step("fine", pose([0.4, -0.3, 0.6, 0.0, 0.2, 0.0])),
            step("bad one", action),
        ];
        let problem = planned(&sequence(steps)).unwrap_err();
        assert_eq!((problem.step, problem.name.as_str()), (1, "bad one"));
        assert!(
            problem.to_string().starts_with("step 2 (bad one)"),
            "{problem}"
        );
        println!("{problem}");
    }
}

#[test]
fn places_from_another_model_are_refused_but_poses_still_work() {
    let mut other = sequence(vec![step("a", pose([0.4, -0.3, 0.6, 0.0, 0.2, 0.0]))]);
    other.model = "something else".into();
    assert!(planned(&other).is_ok());
    let place = Action::Tip {
        place: [0.1, 0.1, 0.3],
    };
    other.steps.push(step("b", place));
    assert_eq!(planned(&other).unwrap_err().step, 1);
}

/// K6: the replay stays within 2% of reach of the path that was shown.
#[test]
fn a_demonstration_is_followed_closely() {
    let model = desktop_arm().mechanism;
    let tip = find_tip(&model).unwrap();
    let names: Vec<String> = (1..=6).map(|i| i.to_string()).collect();
    let shown = |t: f64| -> Vec<f64> {
        let wave = |size: f64, speed: f64| size * (speed * t).sin();
        vec![
            wave(0.7, 0.9),
            0.2 + wave(0.3, 1.3),
            0.5 + wave(0.4, 0.7),
            wave(0.5, 1.1),
            wave(0.4, 0.8),
            0.0,
        ]
    };
    let mut recording = Recording::new(names);
    for sample in 0..400 {
        // The arm rests before and after the person moves it.
        let t = ((f64::from(sample) - 50.0) * 0.02).clamp(0.0, 6.0);
        recording.add(Duration::from_millis(20) * sample, &shown(t));
    }
    let step = recording.into_step("shown").unwrap();
    let Action::Path {
        points, seconds, ..
    } = &step.action
    else {
        panic!("not a path");
    };
    println!("{} points, {seconds:.2} s", points.len());
    assert!(points.len() < 150 && (seconds - 6.0).abs() < 0.1);

    let legs = planned(&sequence(vec![step])).unwrap();
    let Move::Follow(replay) = &legs[1].action else {
        panic!("no path to follow");
    };
    let to_joints = |motors: &[f64]| -> Vec<f64> {
        let read =
            |motor: &mechanism::MotorAddress| Some(motors[motor.0.parse::<usize>().unwrap() - 1]);
        (0..6)
            .map(|j| {
                model
                    .actuation
                    .joint_position(mechanism::JointId(j), read)
                    .unwrap()
            })
            .collect()
    };
    let replayed: Vec<_> = replay
        .samples(2000)
        .iter()
        .map(|pose| tip.place(&model, pose).unwrap())
        .collect();
    let mut worst: f64 = 0.0;
    for sample in 0..300 {
        let place = tip
            .place(&model, &to_joints(&shown(f64::from(sample) * 0.02)))
            .unwrap();
        let near = replayed.iter().map(|other| (other - place).norm());
        worst = worst.max(near.fold(f64::INFINITY, f64::min));
    }
    println!(
        "worst distance from the shown path: {:.2} mm",
        1000.0 * worst
    );
    assert!(worst < 0.02 * 0.4);
}

#[test]
fn a_recording_without_movement_is_no_step() {
    let mut recording = Recording::new(vec!["1".into()]);
    for sample in 0..50 {
        recording.add(Duration::from_millis(20 * sample), &[0.3]);
    }
    assert_eq!(recording.into_step("still"), None);
}
