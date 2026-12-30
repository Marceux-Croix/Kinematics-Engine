//! A camera is knocked out of its place, after and during the learning.

use device::{Camera, Frame, MotorBus};
use estimator::{Observations, find_structure, fit};
use learner::*;
use mechanism::Learned;
use nalgebra::{Isometry3, Point3, Vector3};
use sim::*;
use std::time::Duration;
use vision::{ClassicTracker, Gray, Steady, average};

const SIZE: [u32; 2] = [1280, 720];
const NOISE: f64 = 0.4;

fn camera(world: &SimWorld, seed: u64) -> SimCamera {
    let eye = Point3::new(0.62, -0.42, 0.45);
    let model = webcam("test", eye, Point3::new(0.0, 0.0, 0.24), 58.0, SIZE);
    SimCamera::new(world.clone(), model, SIZE).with_faults(WebcamFaults::poor(seed))
}

fn look(world: &SimWorld, camera: &mut SimCamera) -> Gray {
    let frames: Vec<Frame> = (0..4)
        .map(|_| {
            world.clock().wait(Duration::from_millis(33));
            camera.capture().unwrap()
        })
        .collect();
    average(&frames)
}

#[test]
fn a_bump_is_noticed_and_the_new_place_is_found() {
    let world = SimWorld::new(desktop_arm(), Clock::manual());
    let truth = world.truth();
    let mut model = world.design().mechanism.clone();
    let eye = camera(&world, 0).true_model().clone();
    let points = surface_points(world.design(), 60, 5);
    let size = SIZE.map(f64::from);
    let visible = see_points(world.design(), &eye, size, &truth.joints, &points);
    for (point, _) in points
        .iter()
        .zip(visible)
        .filter(|(_, seen)| seen.is_some())
    {
        let place = Learned::estimated(point.place, 0.0);
        model.links[point.link].points.push(place);
    }
    let bumps = [
        (
            Vector3::new(0.004, 0.0, 0.002),
            Vector3::new(0.0, 0.01, 0.0),
        ),
        (
            Vector3::new(0.01, -0.01, 0.0),
            Vector3::new(0.02, -0.04, 0.03),
        ),
        (
            Vector3::new(-0.02, 0.0, 0.02),
            Vector3::new(-0.03, 0.08, -0.05),
        ),
    ];
    for (seed, (shift, turn)) in bumps.into_iter().enumerate() {
        let mut camera = camera(&world, seed as u64);
        let before = camera.true_model().clone();
        let steady = Steady::new(look(&world, &mut camera), |_, _| false);
        let still = look(&world, &mut camera);
        assert!(!is_bumped(&steady, &still), "still, but seen as bumped");

        camera.bump().by(Isometry3::new(shift, turn));
        let now = look(&world, &mut camera);
        assert!(is_bumped(&steady, &now), "bump {seed} was not noticed");
        let found = find_camera(&model, &before, &truth.joints, &steady, &now).unwrap();
        let real = camera.true_model().pose.value;
        let error = found.pose.value.inv_mul(&real);
        // What counts is where the arm appears in the picture.
        let mut misses: Vec<f64> = model
            .links
            .iter()
            .zip(&truth.link_poses)
            .flat_map(|(link, pose)| link.points.iter().map(move |point| pose * point.value))
            .filter_map(|point| {
                let true_pixel = camera.true_model().project(&point)?;
                Some((found.project(&point)? - true_pixel).norm())
            })
            .collect();
        misses.sort_by(f64::total_cmp);
        let miss = misses[misses.len() / 2];
        println!(
            "bump {seed}: {:.0} px, off by {:.2} mm, {:.3} deg and {miss:.2} px on the arm",
            steady.shift(&now).unwrap(),
            1000.0 * error.translation.vector.norm(),
            error.rotation.angle().to_degrees()
        );
        assert!(miss < 1.0);
        assert!(error.translation.vector.norm() < 0.01);
    }
}

#[test]
fn the_arm_moving_is_not_a_bump() {
    let world = SimWorld::new(desktop_arm(), Clock::manual());
    let mut camera = camera(&world, 3);
    let steady = Steady::new(look(&world, &mut camera), |_, _| false);
    let mut bus = SimMotorBus::new(world.clone());
    for (motor, info) in bus.scan().unwrap().iter().enumerate().take(3) {
        let before = world.truth().joints[motor];
        let here = bus.read(&info.id).unwrap().position.unwrap();
        bus.set_goal(&info.id, here + 0.7).unwrap();
        for _ in 0..150 {
            world.clock().wait(Duration::from_millis(20));
            world.truth();
        }
        assert!((world.truth().joints[motor] - before).abs() > 0.5);
        assert!(!is_bumped(&steady, &look(&world, &mut camera)));
    }
}

/// The bump comes in the middle of the single moves.
#[test]
fn learning_goes_on_after_a_bump() {
    let seen = learn_with_a_bump(Duration::from_secs(150));
    assert_eq!(seen.picture_sizes.len(), 2);
    let kept = seen.tracks.iter().filter(|track| track.camera == 0);
    let earlier = kept.flat_map(|track| track.pixels.iter().flatten()).count();
    assert!(earlier > 1000, "the earlier data was lost");
}

/// Nothing is learned yet, so the program looks for the moving parts again.
#[test]
fn a_bump_during_the_first_look_leaves_one_view() {
    let seen = learn_with_a_bump(Duration::from_secs(20));
    assert_eq!(seen.picture_sizes.len(), 1);
}

/// Checks that the arm is learned well, although its camera is bumped at that time.
fn learn_with_a_bump(at: Duration) -> Observations {
    let world = SimWorld::new(desktop_arm(), Clock::manual());
    let camera = camera(&world, 1);
    let start = camera.true_model().pose.value;
    let bump = camera.bump();
    let turn = Vector3::new(0.02, -0.04, 0.03);
    let change = Isometry3::new(Vector3::new(0.01, 0.0, 0.0), turn);
    let mut cameras: Vec<Box<dyn Camera>> = vec![Box::new(camera)];
    let clock = world.clock().clone();
    let mut bumped = false;
    let watched = watch_arm(
        Tools {
            bus: &mut SimMotorBus::new(world.clone()),
            cameras: &mut cameras,
            wait: &mut |time| {
                clock.wait(time);
                if !bumped && clock.now() > at {
                    bumped = true;
                    bump.by(change);
                }
            },
            tracker: &|| Box::<ClassicTracker>::default(),
            explorer: &mut InformedExplorer::new(NOISE, 1),
            progress: &mut |_| {},
            draft: &mut |_| {},
            rest: &mut |_| {},
        },
        &Plan::default(),
    )
    .unwrap();
    let seen = watched.seen;
    println!("{} poses, views {:?}", seen.motors.len(), watched.views);
    let fit = fit(&seen, &find_structure(&seen, NOISE), NOISE).unwrap();
    // The fit counts from the first view that was kept.
    let first = match seen.picture_sizes.len() {
        1 => start * change,
        _ => start,
    };
    let design = &world.design().mechanism;
    let truth = world.truth();
    let mut errors = vec![];
    for (motor, joint) in design.joints.iter().enumerate() {
        let learned = fit.structure.joint_of(motor).unwrap();
        let sign = design.actuation.terms[motor].ratio.signum();
        let axis = truth.link_poses[motor + 1] * (joint.axis.value * sign);
        let axis = first.inverse() * axis;
        let error = axis.angle(&fit.screws[learned].direction).to_degrees();
        println!(
            "joint {}: {:?}, {error:.2} deg",
            motor + 1,
            fit.doubt(learned)
        );
        assert!(error < 5.0 || fit.doubt(learned).is_some());
        errors.push(error);
    }
    errors.sort_by(f64::total_cmp);
    assert!(errors[3] < 1.0);
    seen
}
