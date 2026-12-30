//! Measures how safe the contact check is with and without the solid shapes.
//!
//! `contact_trial <arm> <cameras> <tilt> <seed> <random positions>`: the tilt is the error of the
//! last three axes in degrees. The output is one line for each kind of positions and each model:
//! the contacts that the check misses, and the free positions that it refuses.

#[path = "../../tests/common/mod.rs"]
mod common;

use common::{
    contact::{Positions, with_bodies},
    learned::learn,
    scenery::{Case, Scenery},
    touch::Touch,
};
use std::{collections::BTreeMap, env, time::Instant};

fn main() {
    let words: Vec<String> = env::args().skip(1).collect();
    let [arm, cameras, tilt, seed, count] = &words[..] else {
        panic!("name the arm, the cameras, the tilt, the seed and the number of positions");
    };
    let case = Case {
        arm: arm.clone(),
        scene: "plain".into(),
        cameras: cameras.parse().expect("a number"),
        width: 1280,
        positions: 120,
        tilt: tilt.parse().expect("a number"),
        seed: seed.parse().expect("a number"),
    };
    let start = Instant::now();
    let scenery = Scenery::new(&case);
    let model = learn(&case, &scenery);
    let solid = with_bodies(&model, &scenery, case.seed);
    let shaped = start.elapsed().as_secs_f64();
    let design = scenery.world.design();
    let mesh = design.mesh.as_ref().expect("an arm with a mesh");
    let touch = Touch::new(&design.mechanism, mesh);
    let count = count.parse().expect("a number");
    let random = Positions::random(&design.mechanism, &touch, count, case.seed);
    let close = random.close(&touch);
    let name = words.join(" ");
    for (kind, positions) in [("random", &random), ("close", &close)] {
        let mut pairs: BTreeMap<[usize; 2], usize> = BTreeMap::new();
        for pair in positions.all.iter().flat_map(|(_, pairs)| pairs) {
            *pairs.entry(*pair).or_default() += 1;
        }
        println!("{name}: {kind}: true contacts of each pair {pairs:?}");
        for (shapes, model) in [("bars", &model.mechanism), ("solid", &solid)] {
            let start = Instant::now();
            let score = positions.score(model);
            let each = start.elapsed().as_secs_f64() / positions.all.len() as f64;
            println!(
                "{name}: {kind}: {shapes}: missed {} of {}, refused {} of {}, {:.0} us each",
                score.missed,
                score.contacts,
                score.refused,
                score.free,
                1e6 * each
            );
        }
    }
    let all = start.elapsed().as_secs_f64();
    println!(
        "{name}: shapes {shaped:.0} s, positions {:.0} s",
        all - shaped
    );
}
