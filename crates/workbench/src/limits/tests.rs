//! The search on the true models of simulated machines, through the safety process.

use super::*;
use crate::devices;
use device::{MotorBus, MotorId};
use mechanism::Status;
use safety::GuardedBus;
use std::sync::atomic::AtomicBool;

/// The machine with limits that are far too narrow, ready for the search.
fn narrow(name: &str, joint: usize, range: [f64; 2]) -> (Limits, GuardedBus, Mechanism) {
    let design = sim::design_by_name(name).unwrap();
    let folder = std::env::temp_dir().join("ke-limits-test");
    let motors = format!("sim:{name}");
    let devices = devices::open(devices::Choice {
        motors: &motors,
        steps_per_turn: None,
        cameras: &[],
        plugins: &folder,
        allowed: &[],
        sim_shape: None,
        sim_table: false,
        sim_readings: None,
    })
    .unwrap();
    let mut bus = devices.motors;
    bus.area_is_clear().unwrap();
    let motors = bus.scan().unwrap();
    let start = motors
        .iter()
        .map(|motor| bus.read(&motor.id).unwrap().position.unwrap())
        .collect();
    let mut model = design.mechanism.clone();
    model.joints[joint].range = Learned::unknown(range, "not measured");
    let limits = Limits {
        bus: Cancellable::for_limits(bus.clone()),
        motors,
        start,
        blocks: vec![],
        model,
    };
    (limits, bus, design.mechanism)
}

/// Searches while the workbench says that it is alive, as its loop does.
fn find(limits: Limits, bus: &GuardedBus) -> Mechanism {
    let done = AtomicBool::new(false);
    let alive = bus.clone();
    thread::scope(|scope| {
        scope.spawn(|| {
            while !done.load(Ordering::SeqCst) {
                let _ = alive.say_alive();
                thread::sleep(Duration::from_millis(50));
            }
        });
        let found = limits.find(&|_| {});
        done.store(true, Ordering::SeqCst);
        found.unwrap().0
    })
}

fn position(bus: &mut GuardedBus, motor: &str) -> f64 {
    bus.read(&MotorId(motor.into())).unwrap().position.unwrap()
}

#[test]
fn the_ends_of_two_jaws_on_one_motor_are_found_and_the_idle_motor_rests() {
    let (limits, mut bus, truth) = narrow("unit-7", 0, [-0.002, 0.002]);
    let model = find(limits, &bus);
    for jaw in [0, 1] {
        let (found, real) = (
            model.joints[jaw].range.clone(),
            truth.joints[jaw].range.value,
        );
        assert!(found.is_known(), "{found:?}");
        for (end, real) in found.value.iter().zip(real) {
            assert!((end - real).abs() < 0.001, "{found:?}");
        }
        // A share of a millimeter, not of a radian.
        let error = found.deviation.unwrap();
        assert!(error < 0.001, "{error}");
    }
    assert_eq!(position(&mut bus, "3"), 0.0);
}

#[test]
fn the_ends_of_the_driven_joint_of_a_linkage_are_found() {
    let (limits, bus, truth) = narrow("fourbar:1", 0, [-0.05, 0.05]);
    let model = find(limits, &bus);
    let (found, real) = (model.joints[0].range.clone(), truth.joints[0].range.value);
    let [low, high] = found.value;
    assert!((high - real[1]).abs() < 0.08, "{found:?} {real:?}");
    // The linkage would touch its base before the other stop, so the search halts.
    assert!(low > real[0] && low < -0.5, "{found:?} {real:?}");
    assert!(!found.is_known());
}

#[test]
fn ends_that_lie_several_motor_turns_away_are_found() {
    for (joint, narrowed) in [(0, [-0.002, 0.002]), (2, [-0.1, 0.1])] {
        let (mut limits, bus, truth) = narrow("screw-7", joint, narrowed);
        // Only the drive of this joint is searched, which saves time.
        for (other, known) in limits.model.joints.iter_mut().enumerate() {
            if (other == 2) != (joint == 2) {
                known.axis.status = Status::Unknown;
            }
        }
        let model = find(limits, &bus);
        let (found, real) = (&model.joints[joint].range, truth.joints[joint].range.value);
        assert!(found.is_known(), "{found:?}");
        for end in 0..2 {
            let off = (found.value[end] - real[end]).abs();
            assert!(off < 0.02 * real[1], "{found:?} {real:?}");
        }
    }
}

#[test]
fn solid_shapes_that_are_too_large_do_not_end_the_search_early() {
    let (mut limits, bus, truth) = narrow("unit-7", 0, [-0.002, 0.002]);
    let size: f64 = {
        let joints = truth.joints.iter();
        let ways = joints.map(|joint| joint.origin.value.translation.vector.norm());
        ways.sum()
    };
    for link in &mut limits.model.links {
        let start = nalgebra::Point3::origin();
        let capsules = vec![(start, start, size)];
        link.body = Some(mechanism::Body {
            capsules,
            ..Default::default()
        });
    }
    let model = find(limits, &bus);
    let (found, real) = (&model.joints[0].range, truth.joints[0].range.value);
    assert!(found.is_known(), "{found:?}");
    for (end, real) in found.value.iter().zip(real) {
        assert!((end - real).abs() < 0.001, "{found:?}");
    }
    assert!(model.links.iter().all(|link| link.body.is_some()));
}
