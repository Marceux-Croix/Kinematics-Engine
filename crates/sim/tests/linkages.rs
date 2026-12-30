//! Closed linkages with known answers: the truth closes, the pictures agree with it,
//! and a seed always gives the same machine.

use device::{Camera, MotorBus, MotorId};
use mechanism::{Drive, link_poses, loop_errors};
use nalgebra::Point3;
use sim::*;
use std::time::Duration;

const SIZE: [u32; 2] = [640, 360];

fn linkage(design: &ArmDesign) -> &Linkage {
    match &design.coupling {
        Coupling::Linked(linkage) => linkage,
        Coupling::Serial => panic!("not a linked machine"),
    }
}

/// Joint positions at a share of the motor's travel.
fn at(design: &ArmDesign, share: f64) -> Vec<f64> {
    let linkage = linkage(design);
    let [low, high] = linkage.stops[0];
    linkage.joints(&[low + share * (high - low)])
}

#[test]
fn the_truth_closes_the_loop_over_the_whole_range() {
    for seed in 0..50 {
        let design = four_bar(seed);
        let mechanism = &design.mechanism;
        assert!(mechanism.validate().is_ok());
        assert_eq!(mechanism.actuators.len(), 1);
        let drives: Vec<Drive> = mechanism.joints.iter().map(|joint| joint.drive).collect();
        assert_eq!(drives, [Drive::Active, Drive::Passive, Drive::Passive]);
        let mut before = at(&design, 0.0);
        for step in 0..=500 {
            let joints = at(&design, step as f64 / 500.0);
            let poses = link_poses(mechanism, &joints).unwrap();
            let gap = loop_errors(mechanism, &poses)[0].norm();
            assert!(gap < 1e-9, "seed {seed}: the loop is open by {gap}");
            for (joint, (now, last)) in mechanism.joints.iter().zip(joints.iter().zip(&before)) {
                assert!(
                    (now - last).abs() < 0.1,
                    "seed {seed}: {} jumps",
                    joint.name
                );
                let [low, high] = joint.range.value;
                assert!((low - 1e-5..=high + 1e-5).contains(now), "seed {seed}");
            }
            before = joints;
        }
    }
}

/// The open machine matches the loop for small moves and not for large ones.
#[test]
fn the_look_alike_has_an_open_branch_in_place_of_the_loop() {
    for seed in 0..20 {
        let (closed, open) = (four_bar(seed), open_four_bar(seed));
        assert!(open.mechanism.loops.is_empty());
        assert_eq!(open.mechanism.links, closed.mechanism.links);
        let near = |motor: f64| {
            let (a, b) = (
                linkage(&closed).joints(&[motor]),
                linkage(&open).joints(&[motor]),
            );
            let apart = a.iter().zip(&b).map(|(a, b)| (a - b).abs());
            apart.fold(0.0, f64::max)
        };
        assert!(near(0.01) < 1e-3, "seed {seed}");
        assert!(near(1.4) > 0.05, "seed {seed}: {}", near(1.4));
    }
}

#[test]
fn a_seed_always_gives_the_same_machine() {
    let draw = |design: ArmDesign| {
        let world = SimWorld::new(design, Clock::manual());
        let model = webcam_around(&world, [50.0, 15.0, 2.2], 55.0, SIZE);
        let corners: Vec<_> = world.design().mesh.as_ref().unwrap().0[0]
            .iter()
            .map(|facet| facet.corners)
            .collect();
        let picture = SimCamera::new(world.clone(), model, SIZE)
            .capture()
            .unwrap();
        (world.design().mechanism.clone(), corners, picture.rgb)
    };
    assert_eq!(draw(four_bar(3)), draw(four_bar(3)));
    assert_eq!(draw(sliding_machine(3)), draw(sliding_machine(3)));
    assert_ne!(draw(four_bar(3)).0, draw(four_bar(4)).0);
}

/// Every part is drawn where the truth says it is: points of its surface project onto
/// pixels that show that part, at that depth.
fn pictures_agree(design: ArmDesign, motors: &[(&str, f64)]) {
    let world = SimWorld::new(design, Clock::manual());
    let mut bus = SimMotorBus::new(world.clone());
    let model = webcam_around(&world, [50.0, 15.0, 2.2], 55.0, SIZE);
    let camera = SimCamera::new(world.clone(), model, SIZE);
    for (motor, goal) in motors {
        let id = MotorId((*motor).into());
        bus.set_goal(&id, *goal).unwrap();
        for _ in 0..200 {
            world.clock().wait(Duration::from_millis(20));
            world.truth();
        }
        assert!((bus.read(&id).unwrap().position.unwrap() - goal).abs() < 0.01);
    }
    let hits = camera.true_hits().unwrap();
    let poses = world.truth().link_poses;
    let eye_from_world = camera.true_model().pose.value.inverse();
    let mesh = world.design().mesh.clone().unwrap();
    for (link, facets) in mesh.0.iter().enumerate() {
        let shown = facets
            .iter()
            .filter(|facet| {
                let [a, b, c] = facet.corners.map(|corner| corner.coords);
                let middle = Point3::from(((a + b + c) / 3.0).cast::<f64>());
                let place = poses[link] * middle;
                let Some(pixel) = camera.true_model().project(&place) else {
                    return false;
                };
                let inside = pixel.x >= 0.0 && pixel.y >= 0.0;
                let inside = inside && pixel.x < SIZE[0] as f64 && pixel.y < SIZE[1] as f64;
                let index = pixel.y as usize * SIZE[0] as usize + pixel.x as usize;
                let depth = (eye_from_world * place).z as f32;
                inside
                    && hits[index]
                        .is_some_and(|hit| hit.link == link && (hit.depth - depth).abs() < 0.004)
            })
            .count();
        assert!(shown >= 10, "part {link} shows {shown} of its points");
    }
}

#[test]
fn the_motors_of_a_linkage_pass_the_shared_checks() {
    for design in [four_bar(1), open_four_bar(1)] {
        let world = SimWorld::new(design, Clock::manual());
        let clock = world.clock().clone();
        device::conformance::check_motor_bus(&mut SimMotorBus::new(world), |time| clock.wait(time));
    }
}

#[test]
fn the_pictures_agree_with_the_truth() {
    for seed in [1, 2, 7] {
        pictures_agree(four_bar(seed), &[("1", 1.0)]);
        pictures_agree(open_four_bar(seed), &[("1", -1.0)]);
    }
}

#[test]
fn the_parts_of_the_sliding_machine_are_where_the_truth_says() {
    pictures_agree(sliding_machine(7), &[("1", 1.8), ("2", 1.0), ("3", -1.0)]);
}

#[test]
fn one_motor_moves_both_jaws_and_one_motor_moves_nothing() {
    let design = sliding_machine(7);
    let linkage = linkage(&design);
    let rest = linkage.joints(&[0.0; 3]);
    let jaws = linkage.joints(&[1.0, 0.0, 0.0]);
    assert!(jaws[0] - rest[0] > 0.005 && jaws[1] - rest[1] < -0.005);
    assert_eq!(jaws[2], rest[2]);
    assert_eq!(linkage.joints(&[0.0, 0.0, 2.0]), rest);
    let world = SimWorld::new(design, Clock::manual());
    let clock = world.clock().clone();
    let mut bus = SimMotorBus::new(world);
    assert_eq!(bus.scan().unwrap().len(), 3);
    device::conformance::check_motor_bus(&mut bus, |time| clock.wait(time));
}

/// The sensors answer the pump and the heater, each with its own delay, and no name
/// says what anything is.
#[test]
fn the_sensors_follow_the_pump_and_the_heater() {
    use device::{InputBus, OutputBus, conformance};
    let design = sliding_machine(7).channels;
    let clock = Clock::manual();
    let mut channels = SimChannels::of(design, clock.clone());
    conformance::check_output_bus(&mut channels, |time| clock.wait(time));
    conformance::check_input_bus(&mut channels, |time| clock.wait(time));
    let ids: Vec<String> = channels
        .outputs()
        .unwrap()
        .into_iter()
        .map(|o| o.id)
        .collect();
    assert_eq!(ids, ["out1", "out2"]);
    clock.wait(Duration::from_secs(60));
    let value = |channels: &mut SimChannels, id| channels.read_input(id).unwrap().value.unwrap();
    let cold = value(&mut channels, "in1");
    channels.set_output("out2", 1.0).unwrap();
    clock.wait(Duration::from_millis(300));
    assert!(value(&mut channels, "in1") - cold < 10.0, "no delay");
    clock.wait(Duration::from_secs(60));
    assert!(value(&mut channels, "in1") > 130.0);
    assert!(value(&mut channels, "in2").abs() < 0.1);
    channels.set_output("out1", 1.0).unwrap();
    clock.wait(Duration::from_secs(5));
    assert!((value(&mut channels, "in2") - 60.0).abs() < 0.1);
}
