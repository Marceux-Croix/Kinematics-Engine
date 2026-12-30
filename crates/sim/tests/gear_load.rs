//! What a motor holds when a gear stands between it and its joint.

use device::MotorBus;
use sim::{ArmDesign, Clock, SimMotorBus, SimWorld, desktop_arm};
use std::time::Duration;

/// The load of the second motor, which holds the arm up, after a move of its joint.
fn load(ratio: f64) -> f64 {
    let mut design: ArmDesign = desktop_arm();
    design.mechanism.actuation.terms[1].ratio *= ratio;
    let world = SimWorld::new(design, Clock::manual());
    let mut bus = SimMotorBus::new(world.clone());
    let motor = bus.scan().unwrap()[1].id.clone();
    let start = bus.read(&motor).unwrap().position.unwrap();
    // The same turn of the joint for every gear.
    bus.set_goal(&motor, start + 0.5 / ratio).unwrap();
    for _ in 0..1000 {
        world.clock().wait(Duration::from_millis(20));
        world.truth();
    }
    bus.read(&motor).unwrap().load.unwrap()
}

#[test]
fn a_motor_that_turns_twice_as_far_holds_half_the_torque() {
    let (straight, geared) = (load(1.0), load(0.5));
    assert!(straight.abs() > 0.02, "{straight}");
    assert!(
        (geared - 0.5 * straight).abs() < 0.02 * straight.abs(),
        "{straight} {geared}"
    );
}
