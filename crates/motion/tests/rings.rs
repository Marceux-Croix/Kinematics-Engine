//! Positions at which a closed ring would come apart are not allowed.

use mechanism::{Drive, passive_joints};
use motion::{ContactChecker, Surroundings};
use sim::{Coupling, design_by_name};

/// Two motors move one ring of four bars. Only the second and the third joint can fit it
/// together, so with a motor on the second one, most positions pull the ring apart.
#[test]
fn a_ring_that_cannot_close_is_not_free() {
    for seed in 0..10 {
        let mut model = design_by_name(&format!("fourbar:{seed}"))
            .unwrap()
            .mechanism;
        model.joints[1].drive = Drive::Active;
        assert_eq!(passive_joints(&model), [2]);
        let around = Surroundings::default();
        let checker = ContactChecker::new(&model, &around, 0.0);
        // Turning only the second joint by a quarter opens the ring.
        assert!(!checker.is_free(&[0.0, 1.57, 0.0]), "seed {seed}");
        assert!(!checker.is_free(&[0.0, -1.57, 0.0]), "seed {seed}");
        let opened = checker.free_distance(&[0.0, 1.57, 0.0]);
        let start = checker.free_distance(&[0.0; 3]);
        assert!(opened < start, "seed {seed}: {opened} against {start}");
    }
}

/// With its one motor, the same ring closes wherever the motor can go.
#[test]
fn a_ring_that_closes_is_not_blocked() {
    for seed in 0..30 {
        let design = design_by_name(&format!("fourbar:{seed}")).unwrap();
        let Coupling::Linked(linkage) = &design.coupling else {
            panic!("a four-bar is linked");
        };
        let around = Surroundings::default();
        let checker = ContactChecker::new(&design.mechanism, &around, 0.0);
        let [low, high] = linkage.stops[0];
        for step in 0..=10 {
            let motor = low + (high - low) * f64::from(step) / 10.0;
            let free = checker.free_distance(&linkage.joints(&[motor]));
            // Bars that lie on each other may touch, but only by a hair.
            assert!(free > -1e-3, "seed {seed} at {motor}: {free}");
        }
    }
}
