//! The parts of the trial with learned models, on a model that is the design itself.

mod common;

use common::{
    contact::Positions,
    ends::{find_ends, within_search},
    plans::Plans,
    saved::Saved,
    touch::Touch,
};

/// An SO-101 whose motors count from other places than its joints.
fn saved() -> Saved {
    let design = sim::so101();
    let mut model = design.mechanism.clone();
    for (joint, start) in design.start.iter().enumerate() {
        let offsets = &mut model.actuation.joint_offsets;
        *offsets.entry(mechanism::JointId(joint)).or_default() -= start;
    }
    let mut saved = Saved {
        arm: "so101".into(),
        start: design.start.clone(),
        motors: vec![0.0; 6],
        model,
        visited: vec![vec![0.0; 6]],
    };
    let motor = |joint| {
        let map = &design.mechanism.actuation;
        let goal = map.motor_goal(mechanism::JointId(joint), design.start[joint]);
        goal.expect("one motor for each joint").1
    };
    saved.motors = (0..6).map(motor).collect();
    saved
}

#[test]
fn positions_go_to_the_learned_model_and_back() {
    let saved = saved();
    let design = sim::so101().mechanism;
    let truth = [0.3, -0.2, 0.5, 0.1, -0.4, 0.2];
    let learned = saved.to_learned(&design, &truth);
    let from_start = truth.iter().zip(&saved.start).map(|(a, b)| a - b);
    for (found, wanted) in learned.iter().zip(from_start) {
        assert!((found - wanted).abs() < 1e-9);
    }
    let back = saved.learned_to_true(&design, &learned).unwrap();
    assert!(back.iter().zip(truth).all(|(a, b)| (a - b).abs() < 1e-9));
}

#[test]
fn a_file_keeps_a_run() {
    let saved = saved();
    let file = std::env::temp_dir().join(format!("saved-run-{}.json", std::process::id()));
    saved.write(&file);
    let read = Saved::read(&file);
    std::fs::remove_file(&file).unwrap();
    assert_eq!(read.model, saved.model);
    assert_eq!([read.start, read.motors], [saved.start, saved.motors]);
}

/// The model has its joints at zero in another pose than the design, so its origins do not fit
/// the design. Only the count of the answers matters here.
#[test]
fn every_question_to_the_planner_gets_one_answer() {
    let mut saved = saved();
    let arm = sim::so101();
    let design = within_search(&arm.mechanism, &saved.start);
    // Joint zero of the design again.
    saved.model = arm.mechanism.clone();
    let touch = Touch::new(&design, arm.mesh.as_ref().unwrap());
    let mut model = saved.model.clone();
    for joint in &mut model.joints {
        joint.range.value = [0.0; 2];
    }
    let share = find_ends(&saved, &mut model, &design, &touch);
    assert!(share > 0.5 && share <= 1.0, "{share}");
    let ends = Positions::random(&design, &touch, 40, 1);
    let plans = Plans::between(&ends, &saved, &model, &design, &touch, 2);
    assert!(plans.asked > 10 && plans.found > 0, "{plans:?}");
    assert_eq!(plans.found + plans.blocked + plans.no_way, plans.asked);
    assert!(plans.touching <= plans.found);
}
