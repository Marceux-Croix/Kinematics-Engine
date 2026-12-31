//! One run of the scene trial (`docs/trials/scene-trial.md`): an arm learns itself in one
//! scene from one camera place. Prints one line for the result table.
//!
//! `scene_trial <arm> <scene> <direction> <height> <distance> <view> <seed>`: direction
//! and height are angles in degrees about the middle of the arm, the distance is in
//! lengths of the arm, and the view angle of the lens is in degrees.
//!
//! When the variable `SECOND` holds an angle, a second webcam of the same kind looks from
//! there, turned by that angle about the arm. `SECOND_VIEW` (degrees) and `SECOND_WIDTH` (pixels)
//! make it another kind of webcam.
//!
//! When the variable `WIDTH` is set, the webcam gives pictures of that width in the shape
//! 16:9. Usual is 1280.
//! When `SOFT` is set too, the webcam has the lens and the light of the usual one, so a larger
//! picture is softer and has more noise.
//!
//! When the variable `NEURAL` names a folder with the files of the neural tracker, that
//! tracker follows the points.
//!
//! When the variable `TIMES` is set, the times of the parts go to the error output.
//!
//! When the variable `REAL` is set, the simulated machine needs as long for its moves as a
//! real one, and the time that a person would wait goes to the error output.
//!
//! When the variable `SEEN` names a folder, what the camera saw is kept there. A second
//! run with the same words solves it again without making the pictures.
//!
//! When the variable `SHAPES` names a folder, the run also finds the solid shapes of the parts,
//! compares them with the true ones, and keeps the learned model there for `learned_trial`.

#[path = "../../tests/common/mod.rs"]
mod common;
mod shapes;
mod timed;
mod true_places;
#[path = "../../../body/tests/common/mod.rs"]
mod truth;

use common::{axis_errors, is_known, tip_error, truth_from_below};
use device::Camera;
use estimator::{Observations, find_structure, fit};
use learner::{InformedExplorer, Plan, Tools, usual_error, watch_arm};
use neural::{Model, NeuralTracker, TrackerFiles};
use shapes::Shapes;
use sim::*;
use std::{
    env, fs,
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
    time::Instant,
};
use timed::{RealTime, Spent, TimedCamera, TimedExplorer};
use true_places::Run;
use vision::{ClassicTracker, Tracker};

const USUAL_WIDTH: u32 = 1280;
/// A joint that is called known must not be wrong by more than this, in degrees.
const MISLED: f64 = 5.0;

fn main() {
    let words: Vec<String> = env::args().skip(1).collect();
    let [arm, scene, numbers @ ..] = &words[..] else {
        panic!("name the arm, the scene and five numbers");
    };
    let numbers: Vec<f64> = numbers
        .iter()
        .map(|n| n.parse().expect("a number"))
        .collect();
    let [direction, height, distance, view, seed] = numbers[..] else {
        panic!("five numbers: direction, height, distance, view and seed");
    };
    let design = ArmDesign {
        scene: Scene::by_name(scene).expect("a known scene"),
        ..design_by_name(arm).expect("a known arm")
    };
    let kept = env::var("SEEN").ok();
    let kept = kept.map(|folder| PathBuf::from(folder).join(words.join("-") + ".json"));
    let result = learn(
        [arm, &words.join("-")],
        design,
        [direction, height, distance],
        view,
        seed as u64,
        kept,
    );
    println!("{arm},{scene},{direction},{height},{distance},{view},{seed},{result}");
}

/// The picture size from the width in this variable, or `usual`.
fn picture_size(variable: &str, usual: u32) -> [u32; 2] {
    let width = env::var(variable).ok();
    let width = width.map_or(usual, |width| width.parse().expect("a width"));
    [width, width * 9 / 16]
}

/// known, misled, middle axis error, middle tip error, largest tip error (shares of
/// reach), points on the arm, share followed, pixel error, seconds, problem, and for
/// each joint its axis error and how far apart the parts of the data put it, in degrees.
fn learn(
    [arm, name]: [&str; 2],
    design: ArmDesign,
    place: [f64; 3],
    first_view: f64,
    seed: u64,
    kept: Option<PathBuf>,
) -> String {
    let begun = Instant::now();
    let size = picture_size("WIDTH", USUAL_WIDTH);
    let (drawing, choosing) = (Spent::default(), Spent::default());
    let timed = |camera: SimCamera, seed| -> Box<dyn Camera> {
        let width = camera.info().width;
        let faults = match env::var_os("SOFT") {
            Some(_) => WebcamFaults::poor(seed)
                .with_smaller_pixels(f64::from(width) / f64::from(USUAL_WIDTH)),
            None => WebcamFaults::poor(seed),
        };
        let camera = camera.with_faults(faults);
        Box::new(TimedCamera(camera, drawing.clone()))
    };
    let world = SimWorld::new(design, Clock::manual());
    let model = webcam_around(&world, place, first_view, size);
    let camera = SimCamera::new(world.clone(), model.clone(), size);
    let mut cameras = vec![timed(camera, seed)];
    let mut true_cameras = vec![model.clone()];
    if let Ok(turned) = env::var("SECOND") {
        let turned: f64 = turned.parse().expect("an angle in degrees");
        let beside = [place[0] + turned, place[1], place[2]];
        let view = env::var("SECOND_VIEW").ok();
        let view = view.map_or(first_view, |view| {
            view.parse().expect("an angle in degrees")
        });
        let size = picture_size("SECOND_WIDTH", size[0]);
        let model = webcam_around(&world, beside, view, size);
        true_cameras.push(model.clone());
        let camera = SimCamera::new(world.clone(), model, size);
        cameras.push(timed(camera, seed + 100));
    }
    let noise = usual_error(&cameras);
    let plan = Plan::default();
    let clock = world.clock().clone();
    let start = truth_from_below(&world, plan.take_up);
    let neural = env::var("NEURAL").ok().map(|folder| {
        let files = TrackerFiles::in_folder(Path::new(&folder)).expect("the tracker files");
        Arc::new(Model::load(&files).expect("a model that works"))
    });
    let fault = Arc::<Mutex<Option<String>>>::default();
    let tracker = || -> Box<dyn Tracker + Send> {
        match &neural {
            Some(model) => Box::new(NeuralTracker::new(model.clone(), fault.clone())),
            None => Box::<ClassicTracker>::default(),
        }
    };
    let mut real = env::var("REAL")
        .is_ok()
        .then(|| RealTime::new(drawing.clone()));
    let mut shapes = Shapes::asked();
    let tools = Tools {
        bus: &mut SimMotorBus::new(world.clone()),
        cameras: &mut cameras,
        wait: &mut |time| {
            clock.wait(time);
            if let Some(real) = &mut real {
                real.wait(time);
            }
        },
        tracker: &tracker,
        explorer: &mut TimedExplorer(InformedExplorer::new(noise, seed), choosing.clone()),
        progress: &mut |_| {},
        draft: &mut |_| {},
        rest: &mut |news| {
            if let Some(shapes) = &mut shapes {
                shapes.hear(news);
            }
        },
    };
    let failed = |problem: String| {
        let seconds = begun.elapsed().as_secs();
        format!("0,0,,,,,,,{seconds},{},,", problem.replace(',', ";"))
    };
    let earlier = kept.as_ref().and_then(|file| fs::read_to_string(file).ok());
    let seen: Observations = match earlier {
        Some(text) => serde_json::from_str(&text).expect("a file that this program wrote"),
        None => match watch_arm(tools, &plan) {
            Ok(watched) => watched.seen,
            Err(error) => return failed(error.to_string()),
        },
    };
    if seen.picture_sizes.len() != true_cameras.len() {
        return failed("a webcam was taken for moved, or the kept file has other webcams".into());
    }
    if let Some(file) = kept {
        let text = serde_json::to_string(&seen).expect("plain numbers");
        fs::write(file, text).expect("the folder of `SEEN` can be written");
    }
    let watched = begun.elapsed();
    let structure = find_structure(&seen, noise);
    let fit = match fit(&seen, &structure, noise) {
        Ok(fit) => fit,
        Err(error) => return failed(error.to_string()),
    };
    if let Some(real) = &real {
        let whole = begun.elapsed() - real.debt();
        eprintln!("a person waits {:.1} minutes", whole.as_secs_f64() / 60.0);
    }
    if env::var("TIMES").is_ok() {
        let solved = begun.elapsed() - watched;
        let following = watched - drawing.time() - choosing.time();
        eprintln!(
            "{} poses; seconds: arm moves {:.0}, simulated drawing {:.0}, following points {:.0}, \
             choosing poses {:.0}, last solution {:.0}",
            seen.motors.len(),
            world.clock().now().as_secs_f64(),
            drawing.time().as_secs_f64(),
            following.as_secs_f64(),
            choosing.time().as_secs_f64(),
            solved.as_secs_f64()
        );
    }
    let errors = axis_errors(&world, &true_cameras, &start, &fit, &seen);
    let known = |motor: &usize| is_known(&fit, *motor);
    let mut of_known: Vec<f64> = (0..errors.len()).filter(known).map(|m| errors[m]).collect();
    of_known.sort_by(f64::total_cmp);
    let misled = of_known.iter().filter(|error| **error > MISLED).count();
    let half = of_known.get(of_known.len() / 2);
    let half = half.map_or(String::new(), |error| format!("{error:.3}"));
    let [tip, worst] = tip_error(&world, &true_cameras, &start, &fit, &seen);
    if let Some(shapes) = shapes {
        let run = Run {
            world: &world,
            cameras: &true_cameras,
            size,
            seen: &seen,
            fit: &fit,
        };
        shapes.compare(&run, &start.joints, arm, name);
    }
    let on_arm: Vec<_> = seen
        .tracks
        .iter()
        .zip(&structure.link_of_track)
        .filter_map(|(track, link)| link.map(|_| track))
        .collect();
    let looks: usize = on_arm
        .iter()
        .map(|t| t.pixels.iter().flatten().count())
        .sum();
    let share = looks as f64 / (on_arm.len() * seen.motors.len()).max(1) as f64;
    let doubts: Vec<_> = (0..fit.solved.len())
        .filter_map(|joint| fit.doubt(joint))
        .collect();
    let apart: Vec<f64> = fit.disagreement.iter().map(|d| d.to_degrees()).collect();
    format!(
        "{},{misled},{half},{tip:.4},{worst:.4},{},{share:.3},{:.2},{},{},{},{}",
        of_known.len(),
        on_arm.len(),
        fit.pixel_error,
        begun.elapsed().as_secs(),
        doubts.first().copied().unwrap_or("").replace(',', ";"),
        spaced(&errors),
        spaced(&apart)
    )
}

fn spaced(numbers: &[f64]) -> String {
    let words: Vec<String> = numbers.iter().map(|n| format!("{n:.2}")).collect();
    words.join(" ")
}
