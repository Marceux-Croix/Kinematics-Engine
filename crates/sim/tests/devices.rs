//! The simulated devices keep the promises of the `device` interfaces.

use device::{Camera, MotorBus, MotorId, conformance};
use mechanism::JointId;
use nalgebra::{Point3, Vector3};
use sim::*;
use std::time::Duration;

fn world(design: ArmDesign) -> SimWorld {
    SimWorld::new(design, Clock::manual())
}

fn run(world: &SimWorld, seconds: f64) {
    for _ in 0..(seconds / 0.02) as usize {
        world.clock().wait(Duration::from_millis(20));
        world.truth();
    }
}

fn camera(world: &SimWorld) -> SimCamera {
    let size = [320, 180];
    let model = webcam(
        "front",
        Point3::new(0.7, -0.7, 0.5),
        Point3::new(0.0, 0.0, 0.2),
        60.0,
        size,
    );
    SimCamera::new(world.clone(), model, size)
}

#[test]
fn motors_pass_the_shared_checks() {
    for design in [desktop_arm(), random_arm(1, 4), random_arm(2, 7)] {
        let world = world(design);
        let clock = world.clock().clone();
        conformance::check_motor_bus(&mut SimMotorBus::new(world), |time| clock.wait(time));
    }
}

#[test]
fn camera_passes_the_shared_checks() {
    let world = world(desktop_arm());
    let clock = world.clock().clone();
    conformance::check_camera(&mut camera(&world), |time| clock.wait(time));
}

#[test]
fn the_picture_changes_when_a_joint_moves() {
    let world = world(desktop_arm());
    let mut camera = camera(&world);
    let before = camera.capture().unwrap().rgb;
    assert_eq!(before, camera.capture().unwrap().rgb);
    SimMotorBus::new(world.clone())
        .set_goal(&MotorId("2".into()), 0.6)
        .unwrap();
    run(&world, 2.0);
    assert_ne!(before, camera.capture().unwrap().rgb);
}

/// Independent of the renderer: the pixel where a link's middle projects must
/// show something other than the table.
#[test]
fn the_picture_agrees_with_the_projection() {
    let world = world(desktop_arm());
    let mut camera = camera(&world);
    let frame = camera.capture().unwrap();
    let truth = world.truth();
    let middle = truth.link_poses[2] * Point3::new(0.0, 0.0, 0.07);
    let pixel = camera.true_model().project(&middle).unwrap();
    let color_at = |x: f64, y: f64| {
        let start = (y as usize * 320 + x as usize) * 3;
        frame.rgb[start..start + 3].to_vec()
    };
    let link = color_at(pixel.x, pixel.y);
    let red_over_blue = f64::from(link[0]) / f64::from(link[2]);
    assert!(
        red_over_blue > 2.0,
        "expected the orange link, got {link:?}"
    );
}

#[test]
fn a_joint_never_passes_its_true_stop() {
    let world = world(desktop_arm());
    let mut bus = SimMotorBus::new(world.clone());
    bus.set_goal(&MotorId("5".into()), 3.0).unwrap();
    run(&world, 6.0);
    let stop = world.design().mechanism.joints[4].range.value[0];
    assert!((world.truth().joints[4] - stop).abs() < 1e-9);
    let load = bus.read(&MotorId("5".into())).unwrap().load.unwrap();
    assert!(load > 0.9, "a stalled motor reports its load, got {load}");
}

#[test]
fn a_hand_moves_a_joint_only_when_torque_is_off() {
    let world = world(desktop_arm());
    let mut bus = SimMotorBus::new(world.clone());
    world.push_joint(JointId(0), 0.7);
    assert_eq!(world.truth().joints[0], 0.0);
    bus.set_torque(&MotorId("1".into()), false).unwrap();
    world.push_joint(JointId(0), 0.7);
    assert_eq!(world.truth().joints[0], 0.7);
}

#[test]
fn slack_delays_a_reversal() {
    let mut design = desktop_arm();
    design.slack = 0.04;
    let world = world(design);
    let mut bus = SimMotorBus::new(world.clone());
    let id = MotorId("1".into());
    let mut settle = |goal: f64| {
        bus.set_goal(&id, goal).unwrap();
        run(&world, 2.0);
        world.truth().joints[0]
    };
    let from_below = settle(0.3);
    settle(0.5);
    let from_above = settle(0.3);
    assert!((from_above - from_below - 0.04).abs() < 2e-3);
}

#[test]
fn random_arms_repeat_and_differ() {
    let axes = |seed| -> Vec<Vector3<f64>> {
        let joints = random_arm(seed, 6).mechanism.joints;
        joints.iter().map(|joint| joint.axis.value).collect()
    };
    assert_eq!(axes(5), axes(5));
    assert_ne!(axes(5), axes(6));
}

/// A camera thread and a hand use the same connection at once.
#[test]
fn a_hand_reaches_an_arm_in_another_process() {
    let viewer = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
    let arm = SimWorld::new(desktop_arm(), Clock::real());
    arm.show_to(viewer.local_addr().unwrap()).unwrap();
    let shown = SimWorld::shown_on(desktop_arm(), viewer).unwrap();
    let watcher = shown.clone();
    let (done, finished) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let camera = std::thread::spawn(move || {
            for _ in 0..200_000 {
                watcher.truth();
            }
        });
        let mut places = [None; 6];
        places[0] = Some(0.4);
        for _ in 0..100 {
            shown.hold(&places);
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        camera.join().unwrap();
        done.send(shown.truth().joints[0]).unwrap();
    });
    let moved = finished.recv_timeout(std::time::Duration::from_secs(20));
    let moved = moved.expect("the hand and the camera wait for each other");
    assert!(moved > 0.02, "the hand did not reach the arm: {moved}");
}

#[test]
fn the_table_holds_the_arm() {
    let world = SimWorld::new(desktop_arm(), Clock::manual());
    let mut bus = SimMotorBus::new(world.clone());
    // Joint 2 bends the arm down to one side until it lies on the table.
    let id = MotorId("2".into());
    bus.set_caps(&id, 1.0, 0.5).unwrap();
    bus.set_goal(&id, -1.5).unwrap();
    for _ in 0..200 {
        world.clock().wait(Duration::from_millis(20));
        world.truth();
    }
    let truth = world.truth();
    let tip = truth.link_poses[6] * Point3::new(0.0, 0.0, 0.04);
    println!("tip at {:.4} m, joint 2 at {:.3}", tip.z, truth.joints[1]);
    assert!(tip.z > 0.0 && tip.z < 0.03);
    assert!(
        bus.read(&id).unwrap().load.unwrap().abs() > 0.4,
        "it does not push back"
    );
    bus.set_goal(&id, 0.0).unwrap();
    for _ in 0..200 {
        world.clock().wait(Duration::from_millis(20));
        world.truth();
    }
    assert!(
        (world.truth().joints[1] - 0.2).abs() < 0.01,
        "it cannot leave the table"
    );
}
