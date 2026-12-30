//! Measures the contact check and the planner with the model of a complete simulated learning
//! run, which `scene_trial` keeps when `SHAPES` is set.
//!
//! `learned_trial <file> <seed> <random positions> <plans> <threads>`: the output has one line
//! for the model with bars only and one for the model with the solid shapes.

#[path = "../tests/common/mod.rs"]
mod common;

use common::{
    contact::{Positions, clearance},
    ends::{find_ends, within_search},
    plans::Plans,
    saved::Saved,
    touch::Touch,
};
use mechanism::Mechanism;
use motion::{ContactChecker, Surroundings};
use std::{env, path::Path, time::Instant};

fn main() {
    let words: Vec<String> = env::args().skip(1).collect();
    let [file, numbers @ ..] = &words[..] else {
        panic!("name the file and four numbers");
    };
    let numbers: Vec<usize> = numbers
        .iter()
        .map(|n| n.parse().expect("a number"))
        .collect();
    let [seed, count, plans, threads] = numbers[..] else {
        panic!("four numbers: the seed, the random positions, the plans and the threads");
    };
    let saved = Saved::read(Path::new(file));
    let design = sim::design_by_name(&saved.arm).expect("a known arm");
    let mesh = design.mesh.as_ref().expect("an arm with a mesh");
    let design = &within_search(&design.mechanism, &saved.start);
    let touch = Touch::new(design, mesh);
    let random = Positions::random(design, &touch, count, seed as u64);
    let close = random.close(&touch);
    let mut ends = Positions::random(design, &touch, 4 * plans, seed as u64 + 5000);
    ends.all.retain(|(_, pairs)| pairs.is_empty());
    ends.all.truncate(2 * plans);
    let name = Path::new(file).file_stem().expect("a file name");
    let name = format!("{} {seed}", name.display());
    for (title, mut model) in variants(&saved.model) {
        let room = find_ends(&saved, &mut model, design, &touch);
        let to_model = |at: &[f64]| saved.to_learned(design, at);
        let nothing = Surroundings::default();
        let begun = Instant::now();
        let checker = ContactChecker::new(&model, &nothing, clearance(&model));
        let prepared = begun.elapsed().as_secs_f64();
        let visited = &saved.visited;
        let refused = visited.iter().filter(|at| !checker.is_free(at)).count();
        let [far, near] = [&random, &close].map(|positions| {
            let score = positions.score_as(&model, to_model);
            format!(
                "missed {}/{} refused {}/{}",
                score.missed, score.contacts, score.refused, score.free
            )
        });
        let begun = Instant::now();
        let p = Plans::between(&ends, &saved, &model, design, &touch, threads);
        println!(
            "{name}: {title}: range {:.0}% | random {far} | close {near} | plans found {}/{} blocked {} no way {} \
             touching {} | visited refused {refused}/{} | {prepared:.2} s + {:.0} s",
            100.0 * room,
            p.found,
            p.asked,
            p.blocked,
            p.no_way,
            p.touching,
            visited.len(),
            begun.elapsed().as_secs_f64()
        );
    }
}

/// The model without the solid shapes, and as it is.
fn variants(model: &Mechanism) -> [(&'static str, Mechanism); 2] {
    let mut bars = model.clone();
    bars.links.iter_mut().for_each(|link| link.body = None);
    [("bars", bars), ("solid", model.clone())]
}
