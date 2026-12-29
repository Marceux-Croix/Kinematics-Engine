//! A machine of any structure learns itself from pictures: closed linkages, machines in which
//! one motor moves several parts, and hands. Prints one line for a result table.
//!
//! `machine_trial <machine> <direction> <height> <distance> <view> <seed>`: the words mean
//! the same as those of `scene_trial`, and so do the variables `SECOND`, `NEURAL` and `SEEN`.
//!
//! The line holds: the words, links right, links not known, links wrong, loops learned, real
//! loops, pixel error, poses, by what share the machine is learned too near, the first doubt, and for each learned link the real
//! link, whether it is known, the largest error of its direction in degrees and of its place
//! as a share of the size of the machine. Then comes the largest error of a passive joint in
//! degrees over the visited range, for a loop, and the seconds come last.

#[path = "../../tests/common/mod.rs"]
#[allow(dead_code)]
mod common;
mod identity;
mod judge;
mod passive;

use common::truth_from_below;
use device::Camera;
use estimator::{Observations, find_structure, fit, to_mechanism};
use identity::{matches, real_links};
use judge::Exam;
use learner::{InformedExplorer, Plan, Tools, watch_arm};
use mechanism::MotorAddress;
use neural::{Model, NeuralTracker, TrackerFiles};
use passive::passive_error;
use sim::*;
use std::{
    env, fs,
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
    time::Instant,
};
use vision::{ClassicTracker, Tracker};

/// Usual error of the point tracker, in pixels.
const NOISE: f64 = 0.4;
const SIZE: [u32; 2] = [1280, 720];
/// A known link must not be wrong by more than this, in degrees and as a share of the size.
const WRONG: [f64; 2] = [5.0, 0.05];

fn main() {
    let words: Vec<String> = env::args().skip(1).collect();
    let numbers: Vec<f64> = words[1..].iter().map(|n| n.parse().unwrap()).collect();
    let [direction, height, distance, view, seed] = numbers[..] else {
        panic!("name the machine, direction, height, distance, view and seed");
    };
    let design = design_by_name(&words[0]).expect("a known machine");
    let kept = env::var("SEEN").ok();
    let kept = kept.map(|folder| {
        let name = words.join("-").replace(':', "_") + ".json";
        PathBuf::from(folder).join(name)
    });
    let begun = Instant::now();
    let place = [direction, height, distance];
    let result = learn(design, place, view, seed as u64, kept);
    let result =
        result.unwrap_or_else(|problem| format!("0,,,,,,,,{},,", problem.replace(',', ";")));
    println!("{},{result},{}", words.join(","), begun.elapsed().as_secs());
}

fn learn(
    design: ArmDesign,
    place: [f64; 3],
    view: f64,
    seed: u64,
    kept: Option<PathBuf>,
) -> Result<String, String> {
    let world = SimWorld::new(design, Clock::manual());
    let model = webcam_around(&world, place, view, SIZE);
    let mut views = vec![model.clone()];
    if let Ok(turned) = env::var("SECOND") {
        let turned: f64 = turned.parse().expect("an angle in degrees");
        let beside = [place[0] + turned, place[1], place[2]];
        views.push(webcam_around(&world, beside, view, SIZE));
    }
    let mut cameras: Vec<Box<dyn Camera>> = views
        .iter()
        .enumerate()
        .map(|(index, view)| {
            let faults = WebcamFaults::poor(seed + 100 * index as u64);
            let camera = SimCamera::new(world.clone(), view.clone(), SIZE).with_faults(faults);
            Box::new(camera) as Box<dyn Camera>
        })
        .collect();
    let plan = Plan::default();
    let start = truth_from_below(&world, plan.take_up);
    let earlier = kept.as_ref().and_then(|file| fs::read_to_string(file).ok());
    let seen: Observations = match earlier {
        Some(text) => serde_json::from_str(&text).expect("a file that this program wrote"),
        None => watch(&world, &mut cameras, &plan, seed)?,
    };
    if let Some(file) = kept {
        let text = serde_json::to_string(&seen).expect("plain numbers");
        fs::write(file, text).expect("the folder of `SEEN` can be written");
    }
    let real = real_links(world.design(), &views, SIZE, &seen);
    let fit = fit(&seen, &find_structure(&seen, NOISE), NOISE).map_err(|e| e.to_string())?;
    let motors = seen.motors[0].len();
    let names: Vec<_> = (0..motors).map(|m| MotorAddress(m.to_string())).collect();
    let learned = to_mechanism(&fit, &seen, &names);
    let range = |motor: usize| {
        let moved = seen
            .motors
            .iter()
            .map(|pose| pose[motor] - seen.motors[0][motor]);
        moved.fold([0.0_f64; 2], |[low, high], at| [low.min(at), high.max(at)])
    };
    let ranges: Vec<_> = (0..motors).map(range).collect();
    let matches = matches(&fit, &real);
    let exam = Exam::new(&world, start, &seen.motors[0], &ranges);
    let (verdicts, too_near) = exam.judge(&learned, &seen.motors[0], &views, &matches);
    let passive = passive_error(world.design(), &learned, &matches, ranges[0]);
    let passive = passive.map_or(String::new(), |error| format!("{error:.2}"));
    let known: Vec<_> = verdicts.iter().filter(|verdict| verdict.is_known).collect();
    let wrong = known
        .iter()
        .filter(|verdict| verdict.turn > WRONG[0] || verdict.shift > WRONG[1])
        .count();
    let details: Vec<String> = verdicts
        .iter()
        .map(|v| {
            let mark = if v.is_known { "+" } else { "?" };
            format!("{}{mark} {:.2} {:.4}", v.link, v.turn, v.shift)
        })
        .collect();
    let doubt = (0..fit.solved.len()).find_map(|joint| fit.doubt(joint));
    Ok(format!(
        "{},{},{wrong},{},{},{:.2},{},{too_near:.3},{},{},{passive}",
        known.len() - wrong,
        verdicts.len() - known.len(),
        learned.loops.len(),
        world.design().mechanism.loops.len(),
        fit.pixel_error,
        seen.motors.len(),
        doubt.unwrap_or("").replace(',', ";"),
        details.join(" | ")
    ))
}

fn watch(
    world: &SimWorld,
    cameras: &mut [Box<dyn Camera>],
    plan: &Plan,
    seed: u64,
) -> Result<Observations, String> {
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
    let clock = world.clock().clone();
    let tools = Tools {
        bus: &mut SimMotorBus::new(world.clone()),
        cameras,
        wait: &mut |time| clock.wait(time),
        tracker: &tracker,
        explorer: &mut InformedExplorer::new(NOISE, seed),
        progress: &mut |_| {},
    };
    let watched = watch_arm(tools, plan).map_err(|error| error.to_string())?;
    Ok(watched.seen)
}
