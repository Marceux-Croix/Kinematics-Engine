//! Learns what each motor does: nothing that a camera sees, one joint together with another
//! motor, or several parts at once.

mod common;

use common::machine::*;
use common::*;
use estimator::{Fit, find_structure, fit, to_mechanism};
use mechanism::{
    JointKind::{Rotating, Sliding},
    Mechanism, MotorAddress,
};
use sim::ArmDesign;

const NOISE: f64 = 0.3;

fn address(motor: usize) -> MotorAddress {
    MotorAddress(motor.to_string())
}

fn learn_from(design: ArmDesign, seed: u64, moves: Vec<Vec<f64>>) -> (Case, Fit, Mechanism) {
    let motors = moves[0].len();
    // The arm stands bent, so that no two axes meet by chance.
    let bent = |pose: &Vec<f64>| {
        let start = [0.3, 0.5, 0.0, 0.0];
        pose.iter().zip(start).map(|(q, at)| q + at).collect()
    };
    let moves = moves.iter().map(bent).collect();
    let case = watch_machine(design, seed, 1, NOISE, moves);
    let fit = fit(&case.seen, &find_structure(&case.seen, NOISE), NOISE).unwrap();
    let names: Vec<_> = (0..motors).map(address).collect();
    let model = to_mechanism(&fit, &case.seen, &names);
    model.validate().unwrap();
    println!(
        "seed {seed}: {:.2} px, notes {:?}",
        fit.pixel_error, model.motor_notes
    );
    for (index, joint) in model.joints.iter().enumerate() {
        println!(
            "  joint {index}: {:?} by {:.3?}, ratio {:.3}, parent {:?}, parts apart {:.2} deg, {:?}",
            joint.kind.value,
            fit.structure.drives[index],
            fit.ratios[index],
            fit.structure.parent[index],
            fit.disagreement[index].to_degrees(),
            fit.doubt(index)
        );
    }
    (case, fit, model)
}

fn learn(design: ArmDesign, seed: u64) -> (Case, Fit, Mechanism) {
    let motors = design.mechanism.actuators.len();
    learn_from(design, seed, motor_moves(seed, motors, 0.45, 24))
}

fn small_arm() -> Vec<Part> {
    vec![
        part(0, Rotating, [0.0, 0.0, 0.02], [0.0, 0.0, 1.0], 0.1),
        part(1, Rotating, [0.0, 0.0, 0.1], [0.0, 1.0, 0.0], 0.15),
        part(2, Rotating, [0.0, 0.0, 0.15], [0.0, 1.0, 0.2], 0.12),
    ]
}

/// Ratios of each motor to the joint, as the model has them.
fn ratio(model: &Mechanism, motor: usize, joint: usize) -> f64 {
    let terms = model.actuation.terms.iter();
    let mut own = terms.filter(|t| t.motor == address(motor) && t.joint.0 == joint);
    own.next().map_or(0.0, |term| term.ratio)
}

#[test]
fn a_motor_that_moves_nothing_visible_gets_a_note_and_no_joint() {
    for seed in 0..3 {
        // Motor 1 drives something inside, for example a fan.
        let terms = [(0, 0, 1.0), (2, 1, 1.0), (3, 2, 1.0)];
        let (case, fit, model) = learn(machine(&small_arm(), &terms), seed);
        assert_eq!(model.joints.len(), 3);
        assert_eq!(model.actuators.len(), 4);
        assert!(
            model
                .actuation
                .terms
                .iter()
                .all(|term| term.motor != address(1))
        );
        assert_eq!(model.motor_notes.len(), 1);
        assert!(model.motor_notes[&address(1)].starts_with("the camera sees"));
        assert!((0..3).all(|joint| fit.doubt(joint).is_none()));
        assert!(axis_errors(&case, &fit).iter().all(|error| *error < 1.5));
    }
}

#[test]
fn two_motors_on_one_joint_are_found_whichever_way_they_push() {
    for (seed, rate) in [(0, 1.0), (1, -1.0), (2, 0.5), (3, -0.7)] {
        let terms = [(0, 0, 1.0), (1, 1, 1.0), (2, 1, rate), (3, 2, 1.0)];
        let (case, fit, model) = learn(machine(&small_arm(), &terms), seed);
        assert_eq!(model.joints.len(), 3, "motors 1 and 2 share a joint");
        let found = ratio(&model, 2, 1) / ratio(&model, 1, 1);
        println!("  rate {rate}: found {found:.4}");
        assert!((found - rate).abs() < 0.01);
        assert!(model.motor_notes.is_empty());
        assert!((0..3).all(|joint| fit.doubt(joint).is_none()));
        assert!(axis_errors(&case, &fit).iter().all(|error| *error < 1.5));
    }
}

/// The shaft ties the two motors together, so neither can move alone.
#[test]
fn two_motors_that_are_tied_together_are_one_joint_with_unknown_parts() {
    for (seed, rate) in [(0, 1.0), (1, -1.0)] {
        let mut moves = motor_moves(seed, 3, 0.45, 24);
        for pose in &mut moves {
            pose.insert(2, rate * pose[1]);
        }
        let terms = [(0, 0, 1.0), (1, 1, 0.5), (2, 1, 0.5 * rate), (3, 2, 1.0)];
        let (case, fit, model) = learn_from(machine(&small_arm(), &terms), seed, moves);
        assert_eq!(model.joints.len(), 3);
        for motor in [1, 2] {
            assert!(model.motor_notes[&address(motor)].contains("always moved together"));
        }
        let whole = ratio(&model, 1, 1) + rate * ratio(&model, 2, 1);
        assert!(
            (whole - 1.0).abs() < 0.01,
            "both together turn it one to one"
        );
        assert!((0..3).all(|joint| fit.doubt(joint).is_none()));
        assert!(axis_errors(&case, &fit).iter().all(|error| *error < 1.5));
    }
}

/// Each joint that is known must be one of the true ones: the same kind, the same axis and
/// the same rate. Returns how many joints of motor `motor` are known.
fn check_shared(case: &Case, fit: &Fit, model: &Mechanism, motor: usize, truth: &[usize]) -> usize {
    let design = &case.design.mechanism;
    let poses = mechanism::link_poses(design, &case.start).unwrap();
    let to_camera = case.cameras[0].pose.value.inverse();
    let mut matched = vec![];
    for joint in (0..model.joints.len()).filter(|&j| ratio(model, motor, j) != 0.0) {
        if fit.doubt(joint).is_some() {
            continue;
        }
        let moves = fit.screws[joint].direction.into_inner() * ratio(model, motor, joint);
        let left = truth.iter().copied().filter(|t| !matched.contains(t));
        let right = left.into_iter().find(|&t| {
            let axis = to_camera * (poses[t + 1] * design.joints[t].axis.value);
            let rate = ratio(design, motor, t);
            let same = moves.angle(&(axis * rate)).to_degrees() < 3.0;
            let turns = design.joints[t].kind.value == Rotating;
            let as_fast = !turns || (moves.norm() - rate.abs()).abs() < 0.03;
            same && as_fast && model.joints[joint].kind.value == design.joints[t].kind.value
        });
        matched.push(right.expect("a known joint that is not there"));
    }
    matched.len()
}

fn arm_with(parts: [Part; 2], rates: [f64; 2]) -> ArmDesign {
    let mut all = small_arm();
    all.extend(parts);
    let [one, other] = rates;
    let terms = [
        (0, 0, 1.0),
        (1, 1, 1.0),
        (2, 2, 1.0),
        (3, 3, one),
        (3, 4, other),
    ];
    machine(&all, &terms)
}

#[test]
fn both_jaws_of_a_turning_gripper_are_found() {
    let mut found = 0;
    for seed in 0..5 {
        let jaws = [
            part(3, Rotating, [0.05, 0.0, 0.12], [0.0, 1.0, 0.0], 0.13),
            part(3, Rotating, [-0.05, 0.0, 0.12], [0.0, 1.0, 0.0], 0.13),
        ];
        let (case, fit, model) = learn(arm_with(jaws, [1.0, -1.0]), seed);
        let known = check_shared(&case, &fit, &model, 3, &[3, 4]);
        println!("  {known} of 2 jaws known");
        found += known;
    }
    assert!(found >= 7, "only {found} of 10 jaws are known");
}

#[test]
fn both_jaws_of_a_sliding_gripper_are_found() {
    let mut found = 0;
    for seed in 0..5 {
        let jaws = [
            part(3, Sliding, [0.07, 0.0, 0.12], [1.0, 0.0, 0.0], 0.13),
            part(3, Sliding, [-0.07, 0.0, 0.12], [1.0, 0.0, 0.0], 0.13),
        ];
        let (case, fit, model) = learn(arm_with(jaws, [0.12, -0.12]), seed);
        let known = check_shared(&case, &fit, &model, 3, &[3, 4]);
        println!("  {known} of 2 jaws known");
        if known == 2 {
            assert_eq!(
                fit.structure.parent[3], fit.structure.parent[4],
                "side by side"
            );
            let rate = ratio(&model, 3, 3) / ratio(&model, 3, 4);
            assert!((rate - 1.0).abs() < 0.03, "both go equally far: {rate:.3}");
        }
        found += known;
    }
    assert!(found >= 7, "only {found} of 10 jaws are known");
}

/// The tip of a finger bends together with its root.
#[test]
fn a_finger_with_two_coupled_joints_is_found_or_left_open() {
    let mut found = 0;
    for seed in 0..5 {
        let finger = [
            part(3, Rotating, [0.0, 0.0, 0.12], [0.0, 1.0, 0.0], 0.13),
            part(4, Rotating, [0.0, 0.0, 0.13], [0.0, 1.0, 0.0], 0.13),
        ];
        let (case, fit, model) = learn(arm_with(finger, [1.0, 1.0]), seed);
        found += check_shared(&case, &fit, &model, 3, &[3, 4]);
    }
    println!("{found} of 10 finger joints known");
    assert!(found >= 6, "only {found} of 10 finger joints are known");
}

/// With no arm that shows the lens, little can be known. Nothing wrong may be stated.
#[test]
fn a_gripper_on_its_own_is_never_stated_wrongly() {
    for seed in 0..4 {
        let jaws = [
            part(0, Rotating, [0.06, 0.0, 0.12], [0.0, 1.0, 0.0], 0.2),
            part(0, Rotating, [-0.06, 0.0, 0.12], [0.0, 1.0, 0.0], 0.2),
        ];
        let terms = [(0, 0, 1.0), (0, 1, -1.0)];
        let (case, fit, model) = learn(machine(&jaws, &terms), seed);
        let known = check_shared(&case, &fit, &model, 0, &[0, 1]);
        println!("  {known} of 2 jaws known");
    }
}
