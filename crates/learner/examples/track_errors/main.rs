//! Compares the points that the tracker followed with the true surface of a simulated arm,
//! and shows how much their errors change the learned axes.
//!
//! `track_errors <recording> <arm> <scene> <direction> <height> <distance> <view> <seed>`:
//! the recording is a file that `scene_trial` kept with its variable `SEEN`, and the other
//! words are those of that run.
//!
//! First come tables of the errors in pixels. Then the arm is solved again several times:
//! from the followed pixels, from true pixels with random errors of the same size, and from
//! mixtures of both. When the axis errors fall with the true pixels, the followed points
//! cause them, and the mixtures show which points. It is also solved with fewer of the
//! points that lie on plain places.
//!
//! The variable `SOLVE` names the solutions to calculate, with commas between them. Usual is all.

#[path = "../../tests/common/mod.rs"]
mod common;
mod mixtures;
mod sightings;
mod surface;
mod tables;
mod thinning;

use common::{axis_errors, is_known, tip_error, truth_from_below};
use estimator::{Observations, Structure, find_structure, fit};
use learner::{Plan, usual_error_at};
use mechanism::CameraModel;
use mixtures::Mixture;
use sim::{ArmDesign, Clock, Scene, SimWorld, Truth, design_by_name, webcam_around};
use std::{env, fs, thread};
use thinning::Thinning;

fn main() {
    let words: Vec<String> = env::args().skip(1).collect();
    let [recording, arm, scene, numbers @ ..] = &words[..] else {
        panic!("name the recording, the arm, the scene and five numbers");
    };
    let numbers: Vec<f64> = numbers
        .iter()
        .map(|n| n.parse().expect("a number"))
        .collect();
    let [direction, height, distance, view, _seed] = numbers[..] else {
        panic!("five numbers: direction, height, distance, view and seed");
    };
    let text = fs::read_to_string(recording).expect("the recording");
    let seen: Observations = serde_json::from_str(&text).expect("a file of `scene_trial`");
    let design = ArmDesign {
        scene: Scene::by_name(scene).expect("a known scene"),
        ..design_by_name(arm).expect("a known arm")
    };
    let world = SimWorld::new(design, Clock::manual());
    let size = seen.picture_sizes[0].map(|side| side as u32);
    let noise = usual_error_at(size[0]);
    let camera = webcam_around(&world, [direction, height, distance], view, size);
    let start = truth_from_below(&world, Plan::default().take_up);

    let sightings = sightings::compare(&seen, &world, &camera, &start);
    tables::print(&sightings);

    let wanted = env::var("SOLVE").ok();
    let is_wanted = |name: &str| {
        let wanted = wanted.as_deref();
        wanted.is_none_or(|names| names.split(',').any(|wanted| wanted == name))
    };
    let mixtures = Mixture::ALL.map(|mixture| (mixture.name(), mixture.apply(&seen, &sightings)));
    let thinned = Thinning::ALL.map(|(name, way)| (name, way.apply(&seen, &sightings)));
    // Every solution starts with the parts that the followed pixels gave, so that only the
    // pixels differ.
    let structure = find_structure(&seen, noise);
    thread::scope(|scope| {
        for (name, changed) in mixtures.into_iter().chain(thinned) {
            if is_wanted(name) {
                let (structure, world, camera, start) = (&structure, &world, &camera, &start);
                scope.spawn(move || {
                    let line = solve(&changed, structure, world, camera, start, noise);
                    println!("solved {name:<14} {line}");
                });
            }
        }
    });
}

/// Solves a recording. Gives the axis error of each joint in degrees, the usual and the
/// largest error of the tip as shares of the reach, the pixel error and the learned joints.
fn solve(
    seen: &Observations,
    structure: &Structure,
    world: &SimWorld,
    camera: &CameraModel,
    start: &Truth,
    noise: f64,
) -> String {
    let fit = match fit(seen, structure, noise) {
        Ok(fit) => fit,
        Err(error) => return error.to_string(),
    };
    let errors = axis_errors(world, std::slice::from_ref(camera), start, &fit, seen);
    let known = (0..errors.len()).filter(|&m| is_known(&fit, m)).count();
    let errors: Vec<_> = errors.iter().map(|e| format!("{e:.2}")).collect();
    let [tip, worst] = tip_error(world, std::slice::from_ref(camera), start, &fit, seen);
    format!(
        "{} tip {tip:.4} {worst:.4} pixel {:.2} known {known}",
        errors.join(" "),
        fit.pixel_error
    )
}
