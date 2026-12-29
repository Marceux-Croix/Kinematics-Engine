//! Learns a machine from a recording: a folder of pictures and the motor positions for each.
//! Nothing moves; the recording gives the poses. See `docs/trials/real-arm-recording.md`.
//!
//! `recording_trial <pictures> <positions.json> <degrees|radians>`: the pictures are binary
//! PPM files (P6), and the positions file is an object from picture name to motor positions.
//! The name of a picture counts without its extension.
//!
//! `NEURAL` names the folder of the neural tracker. Without it the classic tracker is used.
//! `SCALE` says how many times the pictures were enlarged before this run. It scales the
//! tracking error, and the report then gives pixels of the recorded picture.
//! `SEEN` names a file that keeps what the camera saw, so that a second run solves it
//! again without following the points. `CAMERA` names a file with the measured lens. It is
//! read only after the fit, to judge it.

mod held_out;
mod judge;
mod recording;
mod watch;

use estimator::{Fit, Observations, find_structure, fit};
use neural::{Model, NeuralTracker, TrackerFiles};
use recording::Recording;
use std::{
    env, fs,
    path::Path,
    sync::{Arc, Mutex},
    time::Instant,
};
use vision::{ClassicTracker, Tracker};

/// Usual error of the point tracker, in pixels of the recorded picture.
const NOISE: f64 = 0.4;
/// Poses in one block of the recording that is held out together.
const BLOCK: usize = 10;
/// One block of so many is held out.
const PARTS: usize = 5;

fn main() {
    let words: Vec<String> = env::args().skip(1).collect();
    let [pictures, positions, unit] = &words[..] else {
        panic!("name the picture folder, the positions file and the unit");
    };
    let per_unit = match unit.as_str() {
        "degrees" => 1f64.to_radians(),
        "radians" => 1.0,
        _ => panic!("the unit is `degrees` or `radians`"),
    };
    let begun = Instant::now();
    let scale: f64 = env::var("SCALE").map_or(1.0, |scale| scale.parse().expect("a number"));
    let noise = NOISE * scale;
    let seen = see(Path::new(pictures), Path::new(positions), per_unit);
    println!(
        "{} poses, {} points, {:.0} s to here",
        seen.motors.len(),
        seen.tracks.len(),
        begun.elapsed().as_secs_f64()
    );
    let structure = find_structure(&seen, noise);
    println!("parents {:?}", structure.parent);
    println!("motors of each joint {:?}", structure.drives);
    let full = match fit(&seen, &structure, noise) {
        Ok(fit) => fit,
        Err(error) => return println!("the fit of all poses failed: {error}"),
    };
    println!("\nfit of all poses, {:.0} s", begun.elapsed().as_secs_f64());
    describe(&full, &seen, scale);

    let (train, test) = held_out::split(seen.motors.len(), BLOCK, PARTS);
    let part = held_out::only(&seen, &train);
    let structure = find_structure(&part, noise);
    match fit(&part, &structure, noise) {
        Ok(part_fit) => {
            println!("\nfit of {} poses, {} held out", train.len(), test.len());
            describe(&part_fit, &part, scale);
            println!("{}", held_out::score(&part_fit, &seen, &test, scale));
            println!("{}", held_out::axes_apart(&full, &part_fit));
        }
        Err(error) => println!("the fit of the training poses failed: {error}"),
    }
    if let Ok(camera) = env::var("CAMERA") {
        println!("\n{}", judge::lens(&full, Path::new(&camera), scale));
    }
    println!("{:.0} s in all", begun.elapsed().as_secs_f64());
}

fn see(pictures: &Path, positions: &Path, per_unit: f64) -> Observations {
    let kept = env::var("SEEN").ok();
    if let Some(text) = kept.as_ref().and_then(|file| fs::read_to_string(file).ok()) {
        return serde_json::from_str(&text).expect("a file that this program wrote");
    }
    let recording = Recording::open(pictures, positions, per_unit);
    let folder = env::var("NEURAL").ok().filter(|folder| !folder.is_empty());
    let neural = folder.map(|folder| {
        let files = TrackerFiles::in_folder(Path::new(&folder)).expect("the tracker files");
        Arc::new(Model::load(&files).expect("a model that works"))
    });
    let fault = Arc::<Mutex<Option<String>>>::default();
    let mut tracker: Box<dyn Tracker> = match neural {
        Some(model) => Box::new(NeuralTracker::new(model, fault.clone())),
        None => Box::<ClassicTracker>::default(),
    };
    let seen = watch::watch(&recording, tracker.as_mut());
    if let Some(fault) = fault.lock().expect("no panic while locked").as_ref() {
        panic!("the tracker failed: {fault}");
    }
    if let Some(file) = kept {
        let text = serde_json::to_string(&seen).expect("plain numbers");
        fs::write(file, text).expect("the file of `SEEN` can be written");
    }
    seen
}

/// Prints what the fit says it knows about each motor.
fn describe(fit: &Fit, seen: &Observations, scale: f64) {
    let motors = seen.motor_count();
    let mut known = 0;
    for motor in 0..motors {
        let Some(joint) = fit.structure.joint_of(motor) else {
            let note = fit.structure.notes[motor].unwrap_or("no joint");
            println!("motor {motor}: {note}");
            continue;
        };
        let doubt = fit.doubt(joint);
        known += usize::from(doubt.is_none());
        let axis = fit.screws[joint].direction;
        println!(
            "motor {motor}: joint {joint} on {:?}, {:?}, ratio {:.3}, axis ({:.3} {:.3} {:.3}), \
             parts apart {:.1} deg, {} points; {}",
            fit.structure.parent[joint],
            fit.screws[joint].kind,
            fit.ratios[joint],
            axis.x,
            axis.y,
            axis.z,
            fit.disagreement[joint].to_degrees(),
            fit.structure
                .link_of_track
                .iter()
                .filter(|link| **link == Some(joint))
                .count(),
            doubt.unwrap_or("known")
        );
    }
    let lens = fit.lenses[0];
    println!(
        "known {known} of {motors}; pixel error {:.2}; focal {:.1}; radial {:.3} {:.3}; strained {}",
        fit.pixel_error / scale,
        lens.focal / scale,
        lens.radial[0],
        lens.radial[1],
        fit.is_strained
    );
}
