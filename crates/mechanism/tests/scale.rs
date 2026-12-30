//! The size of an arm from one measured length.

use mechanism::*;
use nalgebra::{Isometry3, Vector3};

/// Joint 1 turns about z. Joints 2 and 3 turn about y, 0.5 apart.
fn arm() -> Mechanism {
    let link = |name: &str| Link {
        name: name.into(),
        points: vec![],
        shape: vec![],
        body: None,
        weight: None,
    };
    let joint = |index: usize, axis: Vector3<f64>, up: f64| Joint {
        name: format!("joint {index}"),
        parent: LinkId(index),
        child: LinkId(index + 1),
        kind: Learned::estimated(JointKind::Rotating, 0.0),
        origin: Learned::estimated(Isometry3::translation(0.0, 0.0, up), 0.005),
        axis: Learned::estimated(axis, 0.0),
        range: Learned::estimated([-1.0, 1.0], 0.0),
        drive: Drive::Active,
    };
    Mechanism {
        links: ["base", "a", "b", "c"].map(link).into(),
        joints: vec![
            joint(0, Vector3::z(), 0.2),
            joint(1, Vector3::y(), 0.2),
            joint(2, Vector3::new(0.02, 1.0, 0.0).normalize(), 0.5),
        ],
        ..Default::default()
    }
}

#[test]
fn only_axes_that_lie_apart_can_be_measured() {
    let known = arm().measurable_distances();
    assert_eq!(known.len(), 1);
    let (pair, distance) = known[0];
    assert_eq!(pair, [JointId(1), JointId(2)]);
    assert!((distance - 0.5).abs() < 1e-9);
}

#[test]
fn a_sliding_joint_has_no_line_to_measure_from() {
    let mut arm = arm();
    arm.joints[2].kind = Learned::estimated(JointKind::Sliding, 0.0);
    assert_eq!(arm.measurable_distances(), []);
}

#[test]
fn one_length_sets_the_scale() {
    let mut arm = arm();
    arm.set_measured([JointId(1), JointId(2)], 140.0).unwrap();
    let scale = arm.millimeters_per_unit.unwrap();
    assert!((scale.value - 280.0).abs() < 1e-9);
    assert!((scale.deviation.unwrap() - 2.8).abs() < 1e-9);
}

#[test]
fn a_bad_length_or_pair_is_refused() {
    let mut arm = arm();
    let good = [JointId(1), JointId(2)];
    for length in [0.0, -3.0, f64::NAN] {
        assert_eq!(arm.set_measured(good, length), Err(ScaleError::NotALength));
    }
    let meeting = [JointId(0), JointId(1)];
    assert_eq!(arm.set_measured(meeting, 9.0), Err(ScaleError::NoDistance));
    arm.joints[2].axis = Learned::unknown(Vector3::y(), "hidden");
    assert_eq!(arm.set_measured(good, 9.0), Err(ScaleError::NoDistance));
    assert_eq!(arm.millimeters_per_unit, None);
}
