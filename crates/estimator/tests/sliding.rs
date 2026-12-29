//! Learns machines with joints that slide, and says so when the pictures cannot tell.

mod common;

use common::machine::*;
use common::*;
use estimator::{Fit, find_structure, fit, to_mechanism};
use mechanism::{
    JointKind::{self, Rotating, Sliding},
    Mechanism, MotorAddress, link_poses,
};
use nalgebra::Point3;
use sim::ArmDesign;

const NOISE: f64 = 0.3;

struct Learned {
    case: Case,
    fit: Fit,
    model: Mechanism,
}

fn learn(design: ArmDesign, seed: u64, reach: f64, cameras: usize) -> Learned {
    let count = design.mechanism.actuators.len();
    let moves = motor_moves(seed, count, reach, 24);
    let case = watch_machine(design, seed, cameras, NOISE, moves);
    let fit = fit(&case.seen, &find_structure(&case.seen, NOISE), NOISE).unwrap();
    let names: Vec<_> = (0..count).map(|m| MotorAddress(m.to_string())).collect();
    let model = to_mechanism(&fit, &case.seen, &names);
    for (start, end, radius) in model.links.iter().flat_map(|link| &link.shape) {
        assert!(radius.is_finite() && (end - start).norm().is_finite());
        assert!((end - start).norm() > 1e-6);
    }
    let slides_only = fit.screws.iter().all(|screw| screw.kind == Sliding);
    for joint in &model.joints {
        let is_no_surer = joint.axis.is_known() || !joint.kind.is_known();
        assert!(
            is_no_surer || slides_only,
            "a kind is no surer than its axis"
        );
    }
    for (index, joint) in model.joints.iter().enumerate() {
        println!(
            "seed {seed} joint {index}: {:?}, known {}, parent {:?}, parts apart {:.2} deg, {:?}",
            joint.kind.value,
            joint.kind.is_known(),
            fit.structure.parent[index],
            fit.disagreement[index].to_degrees(),
            fit.doubt(index)
        );
    }
    println!(
        "  axes {:.2?} deg, {:.2} px",
        axis_errors(&case, &fit),
        fit.pixel_error
    );
    Learned { case, fit, model }
}

/// A turning base, a carriage that slides up, a beam that turns and a slide at its end.
/// One unit of a motor moves a carriage by 0.15 or 0.2.
fn mixed_machine() -> ArmDesign {
    machine(
        &[
            part(0, Rotating, [0.0, 0.0, 0.02], [0.0, 0.0, 1.0], 0.15),
            part(1, Sliding, [0.04, 0.0, 0.1], [0.1, 0.0, 1.0], 0.12),
            part(2, Rotating, [0.05, 0.0, 0.1], [0.0, 1.0, 0.0], 0.18),
            part(3, Sliding, [0.0, 0.05, 0.1], [0.3, 1.0, 0.0], 0.12),
        ],
        &[(0, 0, 1.0), (1, 1, 0.15), (2, 2, 1.0), (3, 3, 0.2)],
    )
}

#[test]
fn turning_and_sliding_joints_are_told_apart() {
    let kinds = [Rotating, Sliding, Rotating, Sliding];
    let mut known = 0;
    for seed in 0..5 {
        let Learned { case, fit, model } = learn(mixed_machine(), seed, 0.45, 1);
        for (index, joint) in model.joints.iter().enumerate() {
            if joint.kind.is_known() {
                assert_eq!(joint.kind.value, kinds[index], "seed {seed} joint {index}");
            }
            if joint.axis.is_known() {
                assert!(axis_errors(&case, &fit)[index] < 3.0);
                known += 1;
            }
        }
    }
    assert!(known >= 17, "only {known} of 20 joints are known");
}

/// The learned machine must put its points where the true machine puts them, in poses
/// that nobody has seen.
#[test]
fn a_learned_slide_moves_as_far_as_the_true_one() {
    let Learned { case, fit, model } = learn(mixed_machine(), 1, 0.45, 1);
    let to_camera = case.cameras[0].pose.value.inverse();
    let truth_at = |motors: &[f64]| {
        link_poses(&case.design.mechanism, &joints_at(&case.design, motors)).unwrap()
    };
    let learned_at = |motors: &[f64]| {
        let start = &case.seen.motors[0];
        let read = |address: &MotorAddress| {
            let motor: usize = address.0.parse().unwrap();
            Some(start[motor] + motors[motor])
        };
        let joints: Vec<f64> = (0..model.joints.len())
            .map(|j| {
                model
                    .actuation
                    .joint_position(mechanism::JointId(j), read)
                    .unwrap()
            })
            .collect();
        link_poses(&model, &joints).unwrap()
    };
    let to_learned = model.cameras[0].pose.value;
    // The size of the learned machine is free. The way of the first slide sets it.
    let up = |poses: &[nalgebra::Isometry3<f64>]| poses[2].translation.vector;
    let away = [0.0, 0.4, 0.0, 0.0];
    let true_way = (up(&truth_at(&away)) - up(&truth_at(&[0.0; 4]))).norm();
    let learned_way = (up(&learned_at(&away)) - up(&learned_at(&[0.0; 4]))).norm();
    let size = learned_way / true_way;
    let motors = [0.3, -0.35, 0.25, 0.4];
    let spot = Point3::new(0.02, 0.01, 0.06);
    let in_learned =
        |point: Point3<f64>| to_learned * Point3::from((to_camera * point).coords * size);
    let own = learned_at(&[0.0; 4])[4].inverse() * in_learned(truth_at(&[0.0; 4])[4] * spot);
    let miss = (learned_at(&motors)[4] * own - in_learned(truth_at(&motors)[4] * spot)).norm();
    println!("miss {:.5} of {:.3}", miss / size, 0.4);
    assert!(miss / size < 0.004);
    assert!(fit.solved.iter().all(|solved| *solved));
}

/// The first joint of a machine can slide too.
#[test]
fn a_carriage_that_carries_an_arm_is_found() {
    let design = || {
        machine(
            &[
                part(0, Sliding, [0.0, 0.0, 0.02], [1.0, 0.2, 0.0], 0.1),
                part(1, Rotating, [0.0, 0.0, 0.1], [0.0, 0.0, 1.0], 0.15),
                part(2, Rotating, [0.0, 0.0, 0.15], [0.0, 1.0, 0.0], 0.2),
            ],
            &[(0, 0, 0.3), (1, 1, 1.0), (2, 2, 1.0)],
        )
    };
    let mut known = 0;
    for seed in 0..4 {
        for cameras in [1, 2] {
            let Learned { case, fit, model } = learn(design(), seed, 0.45, cameras);
            for (index, joint) in model.joints.iter().enumerate() {
                if joint.kind.is_known() {
                    let truth = if index == 0 { Sliding } else { Rotating };
                    assert_eq!(joint.kind.value, truth, "seed {seed} joint {index}");
                }
                if joint.axis.is_known() {
                    assert!(axis_errors(&case, &fit)[index] < 3.0);
                    known += 1;
                }
            }
        }
    }
    assert!(known >= 20, "only {known} of 24 joints are known");
}

fn kinds_of(design: impl Fn() -> ArmDesign, reach: f64) -> Vec<Vec<(JointKind, bool)>> {
    (0..4)
        .map(|seed| {
            let joints = learn(design(), seed, reach, 1).model.joints;
            let kind = |joint: &mechanism::Joint| (joint.kind.value, joint.kind.is_known());
            joints.iter().map(kind).collect()
        })
        .collect()
}

/// A long arm that turns by a little through a gear looks nearly like a slide.
#[test]
fn a_turn_that_is_too_small_to_tell_is_unknown() {
    let design = || {
        machine(
            &[
                part(0, Rotating, [0.0, 0.0, 0.02], [0.0, 0.0, 1.0], 0.1),
                part(1, Rotating, [0.0, 0.0, 0.1], [0.0, 1.0, 0.0], 0.35),
            ],
            &[(0, 0, 1.0), (1, 1, 0.04)],
        )
    };
    for joints in kinds_of(design, 0.45) {
        assert_eq!(joints[0], (Rotating, true));
        assert!(!joints[1].1 || joints[1].0 == Rotating, "called a slide");
    }
    let design = || {
        let slow = [(0, 0, 1.0), (1, 1, 0.015)];
        machine(
            &[
                part(0, Rotating, [0.0, 0.0, 0.02], [0.0, 0.0, 1.0], 0.1),
                part(1, Rotating, [0.0, 0.0, 0.1], [0.0, 1.0, 0.0], 0.35),
            ],
            &slow,
        )
    };
    for joints in kinds_of(design, 0.45) {
        // With very little motion there is no joint at all, only a note on the motor.
        let is_open = joints.get(1).is_none_or(|(_, known)| !known);
        assert!(is_open, "a turn of 0.4 degrees cannot be told from a slide");
    }
}

/// Only slides: the angles between them cannot be known without the lens.
#[test]
fn a_machine_that_only_slides_says_what_it_does_not_know() {
    let design = machine(
        &[
            part(0, Sliding, [0.0, 0.0, 0.1], [1.0, 0.0, 0.0], 0.15),
            part(1, Sliding, [0.0, 0.0, 0.1], [0.0, 1.0, 0.0], 0.15),
        ],
        &[(0, 0, 0.3), (1, 1, 0.3)],
    );
    let joints = learn(design, 2, 0.45, 1).model.joints;
    for joint in &joints {
        assert!(!joint.axis.is_known() && joint.axis.reason.is_some());
        assert!(!joint.kind.is_known() || joint.kind.value == Sliding);
    }
}
