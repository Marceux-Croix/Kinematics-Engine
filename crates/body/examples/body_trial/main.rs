//! Measures how well the shapes fit simulated arms.
//!
//! `body_trial <arm> <scene> <cameras> <width> <positions> <tilt> <seed>`: the tilt is the error
//! of the last three axes in degrees. The output is one line for each part and one for all. Each
//! shape has four numbers in percent: the share of the true surface inside it, how far the
//! true surface sticks out (99%), and its distance from the true surface (median and 95%), the
//! last three as shares of the arm's length.

#[path = "../../tests/common/mod.rs"]
mod common;

use body::{bodies, outlines};
use common::{
    judge::{Fit, judge},
    learned::learn,
    scenery::{Case, Scenery},
};
use std::{env, fs, time::Instant};

fn main() {
    let words: Vec<String> = env::args().skip(1).collect();
    let [arm, scene, cameras, width, positions, tilt, seed] = &words[..] else {
        panic!(
            "name the arm, the scene, the cameras, the width, the positions, the tilt and the seed"
        );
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
    let scenery = Scenery::new(&case);
    let model = learn(&case, &scenery);
    let albums = scenery.albums(case.seed);
    let start = Instant::now();
    let sights: Vec<_> = albums
        .iter()
        .flat_map(|album| outlines(&model.mechanism, album))
        .collect();
    let outlined = start.elapsed().as_secs_f64();
    let bodies = bodies(&model.mechanism, &sights).expect("a valid design");
    let all = start.elapsed().as_secs_f64();
    if let Ok(folder) = env::var("MASKS") {
        for (index, sight) in sights.iter().enumerate().step_by(sights.len().div_ceil(6)) {
            let head = format!("P5\n{} {}\n255\n", sight.mask.width, sight.mask.height);
            let gray = |mark| match mark {
                body::Mark::Free => 255,
                body::Mark::Machine => 0,
                body::Mark::Unknown => 128,
            };
            let pixels: Vec<u8> = sight.mask.marks().into_iter().map(gray).collect();
            let bytes = [head.into_bytes(), pixels].concat();
            fs::write(format!("{folder}/{index}.pgm"), bytes).expect("a folder");
        }
    }
    let design = scenery.world.design();
    let mesh = design.mesh.as_ref().expect("an arm with a mesh");
    let verdicts = judge(mesh, &model, &bodies, design.reach());
    let name = words.join(" ");
    for v in &verdicts {
        let [surface, cover, today] = [v.surface, v.cover, v.today].map(show);
        let count = bodies[v.link].cover.len();
        println!(
            "{name}: part {} | {surface} | {cover} ({count}) | {today} | seen {:.0}",
            v.link,
            100.0 * v.seen
        );
    }
    let mean = |pick: &dyn Fn(usize) -> Fit| {
        let count = verdicts.len() as f64;
        let sum = |value: &dyn Fn(Fit) -> f64| {
            (0..verdicts.len()).map(|v| value(pick(v))).sum::<f64>() / count
        };
        show(Fit {
            inside: sum(&|fit| fit.inside),
            sticks_out: sum(&|fit| fit.sticks_out),
            away: [sum(&|fit| fit.away[0]), sum(&|fit| fit.away[1])],
        })
    };
    let [surface, cover, today] = [
        mean(&|v| verdicts[v].surface),
        mean(&|v| verdicts[v].cover),
        mean(&|v| verdicts[v].today),
    ];
    println!(
        "{name}: all | {surface} | {cover} | {today} | {outlined:.1} s + {:.1} s",
        all - outlined
    );
}

fn show(fit: Fit) -> String {
    let [median, most] = fit.away.map(|away| 100.0 * away);
    format!(
        "{:5.1} {:4.2} {median:4.2} {most:4.2}",
        100.0 * fit.inside,
        100.0 * fit.sticks_out
    )
}
