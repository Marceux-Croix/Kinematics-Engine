//! The simulated hand: fingers that branch from a fixed palm, with contact between
//! them, seen as the truth says.

use device::{Camera, MotorBus, conformance};
use motion::{ContactChecker, Surroundings};
use nalgebra::Point3;
use sim::*;

const SIZE: [u32; 2] = [640, 360];

fn hand() -> ArmDesign {
    design_by_name("leap").unwrap()
}

#[test]
fn four_fingers_of_four_joints_branch_from_the_palm() {
    let design = hand();
    let arm = &design.mechanism;
    assert!(arm.validate().is_ok());
    assert_eq!((arm.joints.len(), arm.actuators.len()), (16, 16));
    let parents: Vec<usize> = arm.joints.iter().map(|joint| joint.parent.0).collect();
    assert_eq!(
        parents,
        [0, 1, 2, 3, 0, 5, 6, 7, 0, 9, 10, 11, 0, 13, 14, 15]
    );
    for (joint, start) in arm.joints.iter().zip(&design.start) {
        let [low, high] = joint.range.value;
        assert!(low + 0.3 < *start && start + 0.3 < high, "{}", joint.name);
    }
}

#[test]
fn fingers_touch_each_other_and_the_start_is_free() {
    let design = hand();
    let surroundings = Surroundings::default();
    let checker = ContactChecker::new(&design.mechanism, &surroundings, 0.001);
    assert!(checker.is_free(&design.start));
    // The first two fingers, turned sideways into each other.
    let crossed = [-1.0, 1.0].iter().any(|&side| {
        let mut pose = design.start.clone();
        (pose[1], pose[5]) = (side, -side);
        !checker.is_free(&pose)
    });
    assert!(crossed);
}

#[test]
fn the_motors_pass_the_shared_checks() {
    let world = SimWorld::new(hand(), Clock::manual());
    let clock = world.clock().clone();
    let mut bus = SimMotorBus::new(world);
    assert_eq!(bus.scan().unwrap().len(), 16);
    conformance::check_motor_bus(&mut bus, |time| clock.wait(time));
}

fn camera(world: &SimWorld) -> SimCamera {
    let model = webcam_around(world, [50.0, 15.0, 2.0], 55.0, SIZE);
    SimCamera::new(world.clone(), model, SIZE)
}

#[test]
fn every_part_is_drawn_where_the_truth_says() {
    let world = SimWorld::new(hand(), Clock::manual());
    let camera = camera(&world);
    let hits = camera.true_hits().unwrap();
    let poses = world.truth().link_poses;
    let from_world = camera.true_model().pose.value.inverse();
    let mesh = world.design().mesh.clone().unwrap();
    let shown: Vec<usize> = mesh
        .0
        .iter()
        .enumerate()
        .map(|(link, facets)| {
            let visible = facets.iter().filter(|facet| {
                let [a, b, c] = facet.corners.map(|corner| corner.coords);
                let middle = Point3::from(((a + b + c) / 3.0).cast::<f64>());
                let place = poses[link] * middle;
                let Some(pixel) = camera.true_model().project(&place) else {
                    return false;
                };
                let [x, y] = [pixel.x, pixel.y];
                if !(0.0..f64::from(SIZE[0])).contains(&x)
                    || !(0.0..f64::from(SIZE[1])).contains(&y)
                {
                    return false;
                }
                let depth = (from_world * place).z as f32;
                hits[y as usize * SIZE[0] as usize + x as usize]
                    .is_some_and(|hit| hit.link == link && (hit.depth - depth).abs() < 0.004)
            });
            visible.count()
        })
        .collect();
    // The second part of the thumb is small and can hide behind its neighbors.
    let seen = shown.iter().filter(|&&count| count >= 10).count();
    assert!(seen >= 16, "{shown:?}");
}

#[test]
fn a_seed_and_a_hand_always_give_the_same_picture() {
    let picture = || {
        let world = SimWorld::new(hand(), Clock::manual());
        camera(&world).capture().unwrap().rgb
    };
    assert_eq!(picture(), picture());
}
