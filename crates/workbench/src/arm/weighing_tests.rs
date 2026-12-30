//! The weighing of the parts on a simulated arm, through the commands of the workbench.

use super::{test_arm::*, *};
use mechanism::{Body, CameraModel, Learned};
use nalgebra::{Point3, Vector3};
use protocol::Job;
use std::thread;

/// A solid box around the bar of a link.
fn block(link: &mechanism::Link) -> Body {
    let (start, end, radius) = link.shape[0];
    let low = start.inf(&end) - Vector3::repeat(radius);
    let high = start.sup(&end) + Vector3::repeat(radius);
    let corners: Vec<_> = (0..8)
        .map(|n| {
            let pick = |k: usize| if n >> k & 1 == 0 { low[k] } else { high[k] };
            Point3::new(pick(0), pick(1), pick(2))
        })
        .collect();
    let squares = [
        [0, 2, 3, 1],
        [4, 5, 7, 6],
        [0, 1, 5, 4],
        [2, 6, 7, 3],
        [0, 4, 6, 2],
        [1, 3, 7, 5],
    ];
    let triangles: Vec<_> = squares
        .iter()
        .flat_map(|&[a, b, c, d]| [[a, b, c], [a, c, d]])
        .collect();
    Body {
        seen: vec![true; triangles.len()],
        corners,
        triangles,
        capsules: vec![(start, end, radius)],
    }
}

/// A ready arm with a learned model that has solid parts and two cameras, on a floor, with
/// motors that report the given readings. The weighing is short.
fn ready(readings: &str) -> Arm {
    let mut model = sim::design_by_name("desktop").unwrap().mechanism;
    for link in &mut model.links {
        link.body = Some(block(link));
    }
    let eye = Point3::new(0.6, -0.4, 0.4);
    let camera = |name| sim::webcam(name, eye, Point3::origin(), 58.0, [640, 480]);
    model.cameras = vec![camera("a"), camera("b")];
    let knowledge = Knowledge {
        model: Some(model),
        learned: true,
        floor: Some(0.0),
        ..Knowledge::default()
    };
    let recorder = Recorder::off();
    let mut arm = simulated("desktop", knowledge, &[], recorder, false, Some(readings));
    arm.obey(Command::AreaIsClear).unwrap();
    settle(&mut arm);
    arm.weigh_positions = 3;
    arm.weigh_repeats = 1;
    arm
}

const WEIGH: Command = Command::WeighParts {
    area_is_clear: true,
    known_grams: None,
};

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
fn every_missing_condition_is_refused_with_its_reason() {
    let mut arm = ready("none");
    let refused = |arm: &mut Arm, command| arm.obey(command).unwrap_err();
    let unconfirmed = Command::WeighParts {
        area_is_clear: false,
        known_grams: None,
    };
    assert_eq!(refused(&mut arm, unconfirmed), LOCKED);
    let words = refused(&mut arm, WEIGH);
    assert_eq!(words, "These motors do not report load or power.");

    let mut arm = ready("load");
    let model = arm.knowledge.model.clone().unwrap();
    let with = |arm: &mut Arm, change: &dyn Fn(&mut Mechanism)| {
        let mut changed = model.clone();
        change(&mut changed);
        arm.knowledge.model = Some(changed);
        arm.obey(WEIGH).unwrap_err()
    };
    let words = with(&mut arm, &|m| m.millimeters_per_unit = None);
    assert!(words.contains("no size"), "{words}");
    let words = with(&mut arm, &|m| {
        m.joints[1].axis = Learned::unknown(m.joints[1].axis.value, "not seen");
    });
    assert!(words.contains("joint 2"), "{words}");
    let words = with(&mut arm, &|m| m.cameras = Vec::<CameraModel>::new());
    assert!(words.contains("up is not known"), "{words}");
    arm.knowledge.model = Some(model.clone());
    arm.knowledge.floor = None;
    assert!(refused(&mut arm, WEIGH).contains("how low"));
    arm.knowledge.floor = Some(0.0);
    let weight = Command::WeighParts {
        area_is_clear: true,
        known_grams: Some(-1.0),
    };
    assert!(refused(&mut arm, weight).contains("more than zero"));
    assert!(refused(&mut arm, Command::WeightIsFastened { on: true }).contains("not wait"));
    assert!(arm.learning.is_none() && arm.hello().weighing.is_none());
}

#[test]
fn the_weights_reach_the_model_and_a_new_size_removes_them() {
    let mut arm = ready("servo-power");
    arm.obey(WEIGH).unwrap();
    let state = arm.cycle();
    assert!(matches!(state.job, Some(Job::WeighParts { .. })));
    assert!(arm.obey(WEIGH).is_err(), "one job at a time");
    assert!(arm.obey(Command::SetBoxes { boxes: vec![] }).is_err());
    let state = until(&mut arm, 900, |state| state.job.is_none());
    let report = arm
        .hello()
        .weighing
        .unwrap_or_else(|| panic!("{:?}", state.notice));
    let notice = state.notice.unwrap_or_default();
    assert!(notice.contains("simulation only"), "{notice}");
    assert!(
        !report.proportions && !report.segments.is_empty(),
        "{report:?}"
    );
    assert_eq!(report.parts.len(), 6, "{notice}");
    let model = arm.knowledge.model.clone().unwrap();
    assert!(model.links[1..].iter().all(|link| link.weight.is_some()));
    // The files that the model is saved to hold the weights.
    assert!(mechanism::to_json(&model).unwrap().contains("\"weight\""));

    // After a restart the report comes from the model.
    arm.weighing.report = None;
    assert_eq!(arm.hello().weighing.unwrap().parts.len(), 6);
    let joints = arm.hello().measurable[0].joints;
    arm.obey(Command::SetLength {
        joints,
        millimeters: 200.0,
    })
    .unwrap();
    assert!(arm.hello().weighing.is_none());
}

#[test]
fn with_load_and_no_weight_there_are_only_proportions() {
    let mut arm = ready("load");
    arm.obey(WEIGH).unwrap();
    let state = until(&mut arm, 900, |state| state.job.is_none());
    let report = arm
        .hello()
        .weighing
        .unwrap_or_else(|| panic!("{:?}", state.notice));
    assert!(report.proportions, "{:?}", state.notice);
    let shares: f64 = report.parts.iter().filter_map(|part| part.share).sum();
    assert!((shares - 1.0).abs() < 1e-6, "{report:?}");
    assert!(report.parts.iter().all(|part| part.grams.is_none()));
    let model = arm.knowledge.model.as_ref().unwrap();
    assert!(model.links.iter().all(|link| link.weight.is_none()));
}

#[test]
fn a_known_weight_is_waited_for_and_stop_ends_the_weighing() {
    let mut arm = ready("load");
    let at = arm.motor_positions().unwrap();
    arm.obey(Command::WeighParts {
        area_is_clear: true,
        known_grams: Some(100.0),
    })
    .unwrap();
    let asked = Some(Job::WeighParts {
        joint: None,
        ask: Some(true),
    });
    until(&mut arm, 60, |state| state.job == asked);
    // Nothing moves until the person answers.
    let moved = |a: &[f64], b: &[f64]| a.iter().zip(b).any(|(a, b)| (a - b).abs() > 0.05);
    for _ in 0..50 {
        thread::sleep(CYCLE);
        assert_eq!(arm.cycle().job, asked);
    }
    assert!(!moved(&at, &arm.motor_positions().unwrap()));
    assert!(arm.obey(Command::WeightIsFastened { on: false }).is_err());
    arm.obey(Command::WeightIsFastened { on: true }).unwrap();
    let end = Instant::now() + Duration::from_secs(60);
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
    assert!(arm.hello().weighing.is_none());
    let model = arm.knowledge.model.as_ref().unwrap();
    assert!(model.links.iter().all(|link| link.weight.is_none()));
}
