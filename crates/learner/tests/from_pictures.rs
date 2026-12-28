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

fn learn(design: ArmDesign, poor: Option<u64>) -> Option<f64> {
    let world = SimWorld::new(design, Clock::manual());
    let eye = Point3::new(0.62, -0.42, 0.45);
    let model: CameraModel = webcam("front", eye, Point3::new(0.0, 0.0, 0.24), 58.0, SIZE);
    let mut camera = SimCamera::new(world.clone(), model.clone(), SIZE);
    if let Some(seed) = poor {
        camera = camera.with_faults(WebcamFaults::poor(seed));
    }
    let start = world.truth();
    let clock = world.clock().clone();
    let mut cameras: Vec<Box<dyn Camera>> = vec![Box::new(camera)];
    let seen = watch_arm(
        &mut SimMotorBus::new(world.clone()),
        &mut cameras,
        &mut |time| clock.wait(time),
        &Plan::default(),
        &|| Box::<ClassicTracker>::default(),
    )
    .unwrap();

    let looks: usize = seen.motors.len();
    let kept: usize = seen.tracks.iter().map(|t| t.pixels.iter().flatten().count()).sum();
    println!("{} points, seen in {:.0}% of {looks} looks", seen.tracks.len(), 100.0 * kept as f64 / (looks * seen.tracks.len()) as f64);
    let fit = fit(&seen, &find_structure(&seen, NOISE), NOISE).unwrap();
    let mechanism = &world.design().mechanism;
    let to_camera = model.pose.value.inverse();
    let mut errors: Vec<f64> = vec![];
    for (motor, joint) in mechanism.joints.iter().enumerate() {
        let sign = mechanism.actuation.terms[motor].ratio.signum();
        let truth: Vector3<f64> = to_camera * (start.link_poses[motor + 1] * (joint.axis.value * sign));
        let error = truth.angle(&fit.screws[motor].direction).to_degrees();
        println!("  joint {}: solved {}, {error:.2} deg, rival {:?}, parent {:?}", motor + 1, fit.solved[motor], fit.rivals[motor], fit.structure.parent[motor]);
        if fit.solved[motor] && fit.rivals[motor].is_none() {
            errors.push(error);
        }
    }
    println!("  focal x{:.3}, {:.2} px", fit.lenses[0].focal / model.lens.value.focal, fit.pixel_error);
    errors.sort_by(f64::total_cmp);
    errors.get(errors.len() / 2).copied()
}

#[test]
fn learns_the_desktop_arm_from_clean_pictures() {
    assert!(learn(desktop_arm(), None).unwrap() < 1.5);
}

#[test]
fn learns_the_desktop_arm_from_a_poor_webcam() {
    assert!(learn(desktop_arm(), Some(1)).unwrap() < 1.5);
}
