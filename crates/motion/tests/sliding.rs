//! Machines with a joint that slides.

use mechanism::*;
use motion::{Block, ContactChecker, Surroundings, find_tip, reach_point};
use nalgebra::{Isometry3, Point3, Vector3};

/// A small carriage that slides along x. All lengths are in the units of the model.
fn carriage() -> Mechanism {
    let link = |name: &str, length: f64| Link {
        name: name.into(),
        points: vec![],
        shape: vec![(Point3::origin(), Point3::new(0.0, 0.0, length), 0.001)],
        body: None,
        weight: None,
    };
    let motor = MotorAddress("1".into());
    Mechanism {
        links: vec![link("base", 0.01), link("carriage", 0.05)],
        joints: vec![Joint {
            name: "slide".into(),
            parent: LinkId(0),
            child: LinkId(1),
            kind: Learned::estimated(JointKind::Sliding, 0.0),
            origin: Learned::estimated(Isometry3::translation(0.0, 0.0, 0.02), 0.0),
            axis: Learned::estimated(Vector3::x(), 0.0),
            range: Learned::estimated([-0.2, 0.2], 0.0),
            drive: Drive::Active,
        }],
        actuation: ActuationMap {
            terms: vec![ActuationTerm {
                motor,
                joint: JointId(0),
                ratio: 0.1,
            }],
            ..Default::default()
        },
        ..Default::default()
    }
}

#[test]
fn a_slide_does_not_jump_over_a_thin_wall() {
    let wall = Block {
        low: Point3::new(0.008, -1.0, 0.0),
        high: Point3::new(0.009, 1.0, 0.2),
    };
    let around = Surroundings {
        blocks: vec![wall],
        table: None,
    };
    let machine = carriage();
    let checker = ContactChecker::new(&machine, &around, 0.0);
    assert!(checker.is_free(&[0.0]) && checker.is_free(&[0.018]));
    assert!(!checker.is_move_free(&[0.0], &[0.018], 0.02));
    assert!(checker.is_move_free(&[0.0], &[-0.018], 0.02));
}

#[test]
fn a_slide_brings_the_tip_to_a_point() {
    let machine = carriage();
    let tip = find_tip(&machine).unwrap();
    let target = Point3::new(0.13, 0.0, 0.07);
    let reached = reach_point(&machine, &tip, &target, &[0.0]).unwrap();
    assert!(reached.miss < 1e-4, "misses by {}", reached.miss);
    assert!((reached.positions[0] - 0.13).abs() < 1e-4);
}
