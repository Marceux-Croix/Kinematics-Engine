//! How exact the tips are with and without correction, on a model that is a little
//! wrong, as a learned one is, seen by two poor webcams.

use super::*;
use crate::correcting::{Correcting, Next, size};
use crate::learned_like::Trial;
use motion::{Surroundings, sight_tip};

const TARGETS: usize = 20;

/// Errors of all tips in millimeters: without and with correction.
fn errors(name: &str, network: Option<&Arc<Model>>) -> [Vec<f64>; 2] {
    let mut trial = Trial::new(name);
    let mut errors = [vec![], vec![]];
    let around = Surroundings::default();
    let mut times = vec![];
    for (aim, goal) in trial.targets(TARGETS) {
        let mut present = goal;
        errors[0].extend(trial.errors(&present, &aim));
        let mut correcting = Correcting::new(aim.clone());
        while correcting.may_correct() {
            let now = trial.pictures(&present);
            let began = std::time::Instant::now();
            let tips: Vec<_> = aim.iter().map(|&(tip, _)| trial.tips[tip]).collect();
            let first = FirstLook {
                cameras: &trial.first,
                joints: &trial.start,
            };
            let seen = sightings(&trial.model, &first, &now, &present, &tips, network);
            let sighted: Vec<_> = tips
                .iter()
                .zip(&seen)
                .map(|(tip, seen)| sight_tip(&trial.model, tip, &present, seen, size(&trial.model)))
                .collect();
            times.push(began.elapsed());
            match correcting.next(&trial.model, &around, &present, &sighted) {
                Next::Move(to) => present = to,
                Next::Keep(_) => break,
            }
        }
        errors[1].extend(trial.errors(&present, &aim));
    }
    times.sort();
    let median = times[times.len() / 2];
    let slowest = times[times.len() - 1];
    println!("{name}: median look {median:.3?}, slowest {slowest:.3?}");
    errors
}

fn report(name: &str, errors: &mut [Vec<f64>; 2], reach: f64) -> [f64; 2] {
    let medians = errors.each_mut().map(|errors| {
        errors.sort_by(f64::total_cmp);
        let at = |share: f64| errors[((errors.len() - 1) as f64 * share) as usize];
        [at(0.5), at(0.9), at(1.0)]
    });
    for (what, [median, most, worst]) in ["without", "with"].iter().zip(medians) {
        println!(
            "{name} {what}: median {median:.2} mm ({:.2}%), 90% {most:.2}, worst {worst:.2}",
            100.0 * median / reach
        );
    }
    medians.map(|m| m[0])
}

#[test]
#[ignore = "long; needs the files of the neural tracker: scripts/get-runtime"]
fn correction_brings_the_tips_nearer() {
    let folder = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../models/locotrack");
    let files = neural::TrackerFiles::in_folder(&folder).expect("run scripts/get-runtime first");
    let network = Arc::new(Model::load(&files).unwrap());
    for (kind, network) in [("neural", Some(&network)), ("classical", None)] {
        for name in ["so101", "cr10+gripper", "leap"] {
            let reach = sim::design_by_name(name).unwrap().reach() * 1000.0;
            let mut errors = errors(name, network);
            let [without, with] = report(&format!("{kind} {name}"), &mut errors, reach);
            assert!(with <= without, "{kind} {name}: {with} against {without}");
        }
    }
}
