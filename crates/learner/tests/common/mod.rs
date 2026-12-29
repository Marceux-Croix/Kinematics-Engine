//! Compares what was learned with the true design. For tests and trials only.

use device::MotorBus;
use estimator::{Fit, Observations, to_mechanism};
use mechanism::CameraModel;
use motion::find_tip;
use nalgebra::{Point3, Vector3};
use rand::{RngExt, SeedableRng, rngs::StdRng};
use sim::*;

/// Angle in degrees between the learned and the true axis of the joint of each motor. A
/// motor that no camera saw move anything has no learned axis, which counts as 90 degrees.
pub fn axis_errors(world: &SimWorld, camera: &CameraModel, start: &Truth, fit: &Fit) -> Vec<f64> {
    let mechanism = &world.design().mechanism;
    let to_camera = camera.pose.value.inverse();
    let joints = mechanism.joints.iter().enumerate();
    joints
        .map(|(motor, joint)| {
            let sign = mechanism.actuation.terms[motor].ratio.signum();
            let truth: Vector3<f64> =
                to_camera * (start.link_poses[motor + 1] * (joint.axis.value * sign));
            let learned = fit.structure.joint_of(motor);
            learned.map_or(90.0, |j| truth.angle(&fit.screws[j].direction).to_degrees())
        })
        .collect()
}

/// Whether the joint of a motor is known.
pub fn is_known(fit: &Fit, motor: usize) -> bool {
    let joint = fit.structure.joint_of(motor);
    joint.is_some_and(|joint| fit.doubt(joint).is_none())
}

/// The usual and the largest error of the tip, as shares of the arm's reach. Moves the
/// arm to poses that the fit has not seen, and compares where the learned model puts its
/// tip with where that spot on the arm really is.
pub fn tip_error(
    world: &SimWorld,
    camera: &CameraModel,
    start: &Truth,
    fit: &Fit,
    seen: &Observations,
) -> [f64; 2] {
    let design = &world.design().mechanism;
    let names: Vec<_> = design.actuators.iter().map(|a| a.address.clone()).collect();
    let learned = to_mechanism(fit, seen, &names);
    let Some(tip) = find_tip(&learned) else {
        return [f64::INFINITY; 2];
    };
    // One known length gives the size: the distance from the lens to joint 2.
    let eye = camera.pose.value.translation.vector;
    let frame = start.link_poses[2];
    let axis = frame * design.joints[1].axis.value;
    let true_distance = (frame.translation.vector - eye).cross(&axis).norm();
    let Some(second) = fit.structure.joint_of(1) else {
        return [f64::INFINITY; 2];
    };
    let screw = fit.screws[second];
    let learned_distance = screw.through.coords.cross(&screw.direction).norm();
    let size = true_distance / learned_distance;
    let to_world = |point: Point3<f64>| -> Point3<f64> {
        let in_camera = learned.cameras[0].pose.value.inverse() * point;
        camera.pose.value * Point3::from(in_camera.coords * size)
    };

    let joints = design.joints.len();
    let spot = start.link_poses[joints].inverse()
        * to_world(
            tip.place(&learned, &vec![0.0; learned.joints.len()])
                .unwrap(),
        );
    let reach = world.design().reach();
    let mut rng = StdRng::seed_from_u64(99);
    let mut errors: Vec<f64> = (0..20)
        .map(|_| {
            let moves: Vec<f64> = (0..joints).map(|_| rng.random_range(-0.45..0.45)).collect();
            let ratio = |joint: usize| design.actuation.terms[joint].ratio;
            let truth: Vec<f64> = (0..joints)
                .map(|j| start.joints[j] + ratio(j) * moves[j])
                .collect();
            let real = mechanism::link_poses(design, &truth).unwrap()[joints] * spot;
            let drives = fit.structure.drives.iter();
            let turned: Vec<f64> = drives
                .map(|shares| shares.iter().map(|(m, share)| share * moves[*m]).sum())
                .collect();
            let predicted = to_world(tip.place(&learned, &turned).unwrap());
            (predicted - real).norm() / reach
        })
        .collect();
    errors.sort_by(f64::total_cmp);
    println!(
        "  worst tip error {:.2}% of reach",
        100.0 * errors[errors.len() - 1]
    );
    [errors[errors.len() / 2], errors[errors.len() - 1]]
}

/// The true pose at the start, with the play in the gears taken up as the
/// learning routine does it. The arm goes back to its first goals.
pub fn truth_from_below(world: &SimWorld, margin: f64) -> Truth {
    let mut bus = SimMotorBus::new(world.clone());
    let motors = bus.scan().unwrap();
    let start: Vec<f64> = motors
        .iter()
        .map(|m| bus.read(&m.id).unwrap().position.unwrap())
        .collect();
    for offset in [-margin, 0.0] {
        for (motor, position) in motors.iter().zip(&start) {
            bus.set_goal(&motor.id, position + offset).unwrap();
        }
        for _ in 0..100 {
            world.clock().wait(std::time::Duration::from_millis(20));
            world.truth();
        }
    }
    world.truth()
}
