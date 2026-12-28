//! Learns simulated arms from pictures alone, and compares with the truth.

use device::Camera;
use estimator::{find_structure, fit};
use learner::{Plan, watch_arm};
use mechanism::CameraModel;
use nalgebra::{Point3, Vector3};
use sim::*;
use vision::ClassicTracker;

const SIZE: [u32; 2] = [1280, 720];
/// Usual tracking error in pixels, assumed by the estimator.
const NOISE: f64 = 0.4;

struct Outcome {
    middle: f64,
    known: usize,
    /// Joints that are wrong by more than 5 degrees but reported as certain.
    misled: usize,
}

fn learn(design: ArmDesign, cameras: usize, poor: Option<u64>) -> Outcome {
    let world = SimWorld::new(design, Clock::manual());
    let target = Point3::new(0.0, 0.0, 0.24);
    let eyes = [
        Point3::new(0.62, -0.42, 0.45),
        Point3::new(-0.20, -0.75, 0.38),
    ];
    let models: Vec<CameraModel> = eyes[..cameras]
        .iter()
        .map(|eye| webcam("test", *eye, target, 58.0, SIZE))
        .collect();
    let mut cameras: Vec<Box<dyn Camera>> = vec![];
    for (index, model) in models.iter().enumerate() {
        let camera = SimCamera::new(world.clone(), model.clone(), SIZE);
        cameras.push(Box::new(match poor {
            Some(seed) => camera.with_faults(WebcamFaults::poor(seed + index as u64)),
            None => camera,
        }));
    }
    let start = world.truth();
    let clock = world.clock().clone();
    let seen = watch_arm(
        &mut SimMotorBus::new(world.clone()),
        &mut cameras,
        &mut |time| clock.wait(time),
        &Plan::default(),
        &|| Box::<ClassicTracker>::default(),
        &mut |_| {},
    )
    .unwrap();
    println!("{} points", seen.tracks.len());
    let mut outcome = Outcome {
        middle: f64::INFINITY,
        known: 0,
        misled: 0,
    };
    let fit = match fit(&seen, &find_structure(&seen, NOISE), NOISE) {
        Ok(fit) => fit,
        Err(error) => {
            println!("  no answer: {error}");
            return outcome;
        }
    };
    let mechanism = &world.design().mechanism;
    let to_camera = models[0].pose.value.inverse();
    let mut errors: Vec<f64> = vec![];
    for (motor, joint) in mechanism.joints.iter().enumerate() {
        let sign = mechanism.actuation.terms[motor].ratio.signum();
        let truth: Vector3<f64> =
            to_camera * (start.link_poses[motor + 1] * (joint.axis.value * sign));
        let error = truth.angle(&fit.screws[motor].direction).to_degrees();
        let known = fit.doubt(motor).is_none();
        let parent = fit.structure.parent[motor];
        let apart = fit.disagreement[motor].to_degrees();
        println!(
            "  joint {}: known {known}, {error:.2} deg, parts {apart:.2} deg apart, parent {parent:?}",
            motor + 1
        );
        if known {
            errors.push(error);
        }
    }
    let focal = fit.lenses[0].focal / models[0].lens.value.focal;
    println!("  focal x{focal:.3}, {:.2} px", fit.pixel_error);
    errors.sort_by(f64::total_cmp);
    outcome.known = errors.len();
    outcome.misled = errors.iter().filter(|error| **error > 5.0).count();
    if let Some(middle) = errors.get(errors.len() / 2) {
        outcome.middle = *middle;
    }
    outcome
}

fn arm_with(surface: Surface) -> ArmDesign {
    ArmDesign {
        surface,
        ..desktop_arm()
    }
}

#[test]
fn learns_from_clean_pictures() {
    let outcome = learn(desktop_arm(), 1, None);
    assert!(outcome.middle < 1.5 && outcome.known == 6);
}

#[test]
fn learns_from_a_poor_webcam() {
    let outcome = learn(desktop_arm(), 1, Some(1));
    assert!(outcome.middle < 1.5 && outcome.known >= 5);
}

#[test]
fn learns_from_two_poor_webcams() {
    let outcome = learn(desktop_arm(), 2, Some(1));
    assert!(outcome.middle < 1.5 && outcome.known >= 5);
}

#[test]
fn learns_a_stickered_arm_from_a_poor_webcam() {
    let outcome = learn(arm_with(Surface::Stickered), 1, Some(1));
    assert!(outcome.middle < 1.5 && outcome.known >= 5);
}

/// A bare arm may be too hard, but the program must not claim a wrong answer.
#[test]
fn a_bare_arm_gives_no_false_certainty() {
    let outcome = learn(arm_with(Surface::Bare), 1, Some(1));
    let Outcome { known, middle, .. } = outcome;
    println!("{known} of 6 joints known, middle {middle:.2} deg");
    assert_eq!(outcome.misled, 0);
}
