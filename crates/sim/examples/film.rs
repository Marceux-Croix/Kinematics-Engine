//! Films a simulated arm that swings all its joints. Writes raw 1280x720 RGB pictures to
//! the standard output, 15 for each second:
//!
//! `film <arm> <scene> <direction> <height> <distance> <view> <pictures> [clean]`
//!
//! Directions and heights are in degrees about the middle of the arm, distances in
//! lengths of the arm. With `clean`, the camera has no faults.

use device::{Camera, MotorBus};
use mechanism::JointId;
use sim::*;
use std::{env, io::Write, time::Duration};

const SIZE: [u32; 2] = [1280, 720];
const PICTURES_A_SECOND: f64 = 15.0;

fn main() -> std::io::Result<()> {
    let words: Vec<String> = env::args().skip(1).collect();
    let number = |index: usize| words[index].parse::<f64>().expect("a number");
    let design = ArmDesign {
        scene: Scene::by_name(&words[1]).expect("a known scene"),
        ..design_by_name(&words[0]).expect("a known arm")
    };
    let world = SimWorld::new(design, Clock::manual());
    let model = webcam_around(&world, [number(2), number(3), number(4)], number(5), SIZE);
    let mut camera = SimCamera::new(world.clone(), model, SIZE);
    if words.get(7).is_none_or(|word| word != "clean") {
        camera = camera.with_faults(WebcamFaults::poor(1));
    }
    // With the motors off, the joints can be placed as a hand would.
    let mut bus = SimMotorBus::new(world.clone());
    for motor in bus.scan().expect("the simulated bus answers") {
        bus.set_torque(&motor.id, false)
            .expect("the simulated bus answers");
    }
    let start = world.truth().joints;
    let mut out = std::io::stdout().lock();
    for picture in 0..number(6) as usize {
        let time = picture as f64 / PICTURES_A_SECOND;
        for (joint, from) in start.iter().enumerate() {
            let pace = 0.35 + 0.12 * joint as f64;
            world.push_joint(JointId(joint), from + 0.45 * (pace * time).sin());
        }
        world
            .clock()
            .wait(Duration::from_secs_f64(1.0 / PICTURES_A_SECOND));
        out.write_all(&camera.capture().expect("the simulated camera answers").rgb)?;
    }
    Ok(())
}
