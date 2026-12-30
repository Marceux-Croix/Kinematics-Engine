//! Chains, branches and loops in one graph, and the file format.

use mechanism::*;
use nalgebra::{Isometry3, Point3, Vector3};
use std::f64::consts::FRAC_PI_2;

fn link(name: &str) -> Link {
    Link {
        name: name.into(),
        points: vec![Learned::estimated(Point3::new(0.1, 0.0, 0.0), 0.001)],
        shape: vec![],
        body: None,
        weight: None,
    }
}

fn hinge(name: &str, parent: usize, child: usize, x: f64, drive: Drive) -> Joint {
    Joint {
        name: name.into(),
        parent: LinkId(parent),
        child: LinkId(child),
        kind: Learned::estimated(JointKind::Rotating, 0.0),
        origin: Learned::estimated(Isometry3::translation(x, 0.0, 0.0), 0.001),
        axis: Learned::estimated(Vector3::z(), 0.01),
        range: Learned::unknown([-1.0, 1.0], "limits not probed"),
        drive,
    }
}

/// A parallelogram: ground 2 long, cranks 1 long, coupler 2 long.
fn four_bar() -> Mechanism {
    let mut left = hinge("left crank", 0, 1, 0.0, Drive::Active);
    left.origin.value = Isometry3::rotation(Vector3::z() * FRAC_PI_2);
    let motor = MotorAddress("7".into());
    Mechanism {
        links: ["ground", "left", "coupler"].map(link).to_vec(),
        joints: vec![left, hinge("coupler hinge", 1, 2, 1.0, Drive::Passive)],
        loops: vec![],
        actuators: vec![Actuator {
            address: motor.clone(),
            reports_position: true,
            reports_load: true,
            torque_limit: Some(1.0),
            speed_limit: None,
        }],
        actuation: ActuationMap {
            terms: vec![ActuationTerm {
                motor,
                joint: JointId(0),
                ratio: 1.0,
            }],
            ..Default::default()
        },
        ..Default::default()
    }
}

#[test]
fn chain_poses_follow_the_joints() {
    let poses = link_poses(&four_bar(), &[0.0, -FRAC_PI_2]).unwrap();
    let coupler_end = poses[2] * Point3::new(2.0, 0.0, 0.0);
    assert!((coupler_end - Point3::new(2.0, 1.0, 0.0)).norm() < 1e-12);
}

#[test]
fn loop_error_is_zero_only_when_the_loop_closes() {
    let mut bar = four_bar();
    bar.links.push(link("right"));
    let mut right = hinge("right crank", 0, 3, 2.0, Drive::Passive);
    right.origin.value *= Isometry3::rotation(Vector3::z() * FRAC_PI_2);
    bar.joints.push(right);
    bar.loops.push(LoopClosure {
        link_a: LinkId(2),
        pose_a: Isometry3::translation(2.0, 0.0, 0.0),
        link_b: LinkId(3),
        pose_b: Isometry3::translation(1.0, 0.0, 0.0),
        hinged: true,
    });
    bar.validate().unwrap();
    let error =
        |positions: [f64; 3]| loop_errors(&bar, &link_poses(&bar, &positions).unwrap())[0].norm();
    assert!(error([0.3, -FRAC_PI_2 - 0.3, 0.3]) < 1e-12);
    assert!(error([0.3, -FRAC_PI_2, 0.3]) > 0.1);
}

#[test]
fn a_second_parent_is_refused() {
    let mut bar = four_bar();
    bar.joints.push(hinge("extra", 0, 2, 2.0, Drive::Passive));
    assert_eq!(
        bar.validate(),
        Err(GraphError::TwoParents("coupler".into()))
    );
}

#[test]
fn a_cycle_is_refused() {
    let mut bar = four_bar();
    bar.joints.push(hinge("back", 2, 0, 2.0, Drive::Passive));
    assert!(matches!(bar.validate(), Err(GraphError::Cycle(_))));
}

#[test]
fn json_round_trip_keeps_everything() {
    let bar = four_bar();
    assert_eq!(from_json(&to_json(&bar).unwrap()).unwrap(), bar);
}

#[test]
fn another_file_version_is_refused() {
    let text = to_json(&four_bar())
        .unwrap()
        .replacen("\"version\": 1", "\"version\": 2", 1);
    assert!(matches!(from_json(&text), Err(FormatError::Version(2))));
}
