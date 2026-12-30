//! An arm presses its tip on a hard table with its own motors.

use device::{MotorBus, MotorId};
use mechanism::LinkId;
use sim::{Clock, Gears, HardTable, SimMotorBus, SimWorld, desktop_arm};
use std::time::Duration;

/// Bends the shoulder down slowly and returns the world and what motor 2 says at each step.
fn bend_down(torque: f64) -> (SimWorld, Vec<[f64; 3]>) {
    let clock = Clock::manual();
    let mut design = desktop_arm();
    design.start = vec![0.0, 1.3, 0.3, 0.0, 0.0, 0.0];
    let world = SimWorld::new(design, clock.clone());
    world.put_on(HardTable::desk(), Gears::hobby());
    let mut bus = SimMotorBus::new(world.clone());
    let shoulder = MotorId("2".into());
    bus.set_caps(&shoulder, 1.0, torque).unwrap();
    let start = bus.read(&shoulder).unwrap().position.unwrap();
    let told = (0..500).map(|cycle| {
        // This motor turns against its joint.
        let goal = start - 0.001 * f64::from(cycle);
        bus.set_goal(&shoulder, goal).unwrap();
        clock.wait(Duration::from_millis(20));
        let state = bus.read(&shoulder).unwrap();
        [goal, state.position.unwrap(), state.load.unwrap()]
    });
    let told = told.collect();
    (world, told)
}

#[test]
fn the_table_stops_the_tip_and_the_motor_lags_behind_its_goal() {
    let (world, told) = bend_down(1.0);
    let lag = |cycle: usize| told[cycle][1] - told[cycle][0];
    assert!(lag(50) < 0.012, "free: {}", lag(50));
    assert!(lag(499) > 0.03, "pressed: {}", lag(499));
    assert!((told[499][2] - told[50][2]).abs() > 0.1, "the load rises");
    let (pressed, largest) = world.pressed();
    let pressed = pressed.expect("the tip is on the table");
    assert_eq!(pressed.link, LinkId(6));
    assert!(
        pressed.force > 0.5 && largest < 20.0,
        "{pressed:?}, {largest}"
    );
    let truth = world.truth();
    let end = truth.link_poses[6] * nalgebra::Point3::new(0.0, 0.0, 0.04);
    let above = end.z - 0.012 - HardTable::desk().height_at(end.x, end.y);
    assert!(above.abs() < 3e-4, "{above}");
}

#[test]
fn a_weak_motor_presses_no_harder_than_its_cap() {
    let force = |torque: f64| bend_down(torque).0.pressed().1;
    let (weak, strong) = (force(0.45), force(1.0));
    assert!(weak < strong, "{weak} {strong}");
}
