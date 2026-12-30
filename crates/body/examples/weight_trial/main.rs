//! Estimates the weight of each part from its found shape, against published weights.
//!
//! `weight_trial <arm> <scene> <cameras> <width> <positions> <tilt> <seed> <noise>`: the first
//! seven words are those of `body_trial`. The last is the error of each torque in percent of the
//! usual torque of the arm. The torques come from the published weights and centers of weight,
//! which are not the ones of the simulated motors. `MJCF=<file>` also writes a MuJoCo file.

#[path = "../../tests/common/mod.rs"]
mod common;
mod published;

use body::{attach, bodies, outlines};
use common::{
    learned::learn,
    scenery::{Case, Scenery},
};
use mechanism::LinkId;
use nalgebra::{DVector, Vector3};
use rand::{RngExt, SeedableRng, rngs::StdRng};
use std::env;
use weights::{Gravity, PlanSettings, Reading, Sample, Setup, Up, plan, solve};

fn main() {
    let words: Vec<String> = env::args().skip(1).collect();
    let [arm, scene, cameras, width, positions, tilt, seed, noise] = &words[..] else {
        panic!("name the eight values");
    };
    let case = Case {
        arm: arm.clone(),
        scene: scene.clone(),
        cameras: cameras.parse().expect("a number"),
        width: width.parse().expect("a number"),
        positions: positions.parse().expect("a number"),
        tilt: tilt.parse().expect("a number"),
        seed: seed.parse().expect("a number"),
    };
    let noise: f64 = noise.parse().expect("a number");
    let scenery = Scenery::new(&case);
    let mut model = learn(&case, &scenery).mechanism;
    let sights: Vec<_> = scenery
        .albums(case.seed)
        .iter()
        .flat_map(|album| outlines(&model, album))
        .collect();
    let found = bodies(&model, &sights).expect("a valid design");
    attach(&mut model, found);

    let design = scenery.world.design();
    let gravity = Gravity::new(&design.mechanism).expect("no loops");
    let parts = published::parts(arm);
    let truth = DVector::from_iterator(
        4 * gravity.links().len(),
        gravity.links().iter().flat_map(|link| {
            let (mass, center) = parts[link.0];
            [mass, mass * center[0], mass * center[1], mass * center[2]]
        }),
    );
    let up = Up {
        direction: Vector3::z(),
        deviation: 0.02,
    };
    let ranges = design.mechanism.joints.iter().map(|j| j.range.value);
    let settings = PlanSettings::new(ranges.map(|r| r.map(|v| v.clamp(-3.0, 3.0))).collect());
    let plan = plan(&gravity, up, &settings, &|_| true).expect("a plan");
    let mut readings = vec![];
    for joint in &plan.joints {
        for at in &joint.positions {
            let torques = gravity.regressor(at, up.direction).expect("a position") * &truth;
            readings.push((joint.motor, at.clone(), torques[joint.motor]));
        }
    }
    let count = readings.len() as f64;
    let usual = (readings.iter().map(|r| r.2 * r.2).sum::<f64>() / count).sqrt();
    let deviation = noise / 100.0 * usual;
    let mut rng = StdRng::seed_from_u64(case.seed);
    let samples: Vec<Sample> = readings
        .into_iter()
        .map(|(motor, joints, torque)| {
            // The sum of twelve even numbers is close to a normal error.
            let error: f64 = (0..12).map(|_| rng.random_range(-0.5..0.5)).sum();
            Sample {
                joints,
                motor,
                reading: Reading::Torque(torque + deviation * error),
                deviation,
                weighted: false,
            }
        })
        .collect();
    let setup = Setup {
        mechanism: &model,
        up,
        rated_torque: vec![],
        weight: None,
    };
    let weights = solve(&setup, &samples).expect("a solution");
    if let Ok(file) = env::var("MJCF") {
        weights.give(&mut model);
        let text = mechanism::to_mjcf(&model).expect("a machine with a size");
        std::fs::write(file, text).expect("a folder");
    }
    let name = words.join(" ");
    for part in weights.estimated() {
        let LinkId(link) = part.link;
        let (mass, center) = parts[link];
        let grams = part
            .mass
            .map(|m| (1000.0 * m.value, 1000.0 * m.deviation, m.value / mass));
        let off = weights.middle(part.link).map(|(place, spread)| {
            let off = (place - Vector3::from(center)) / spread;
            (off.x, off.y, off.z, 1000.0 * spread)
        });
        let sure = if part.doubt.is_none() { "" } else { " (guess)" };
        println!(
            "{name}: part {link} | true {:.0} g | estimate {grams:.2?}{sure} | off {off:.2?}",
            1000.0 * mass
        );
    }
}
