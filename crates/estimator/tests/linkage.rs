//! Learns closed linkages, and the open machines that look like them.

mod common;

use common::{Case, linkage::*};
use mechanism::{Mechanism, solve_passive};
use sim::{ArmDesign, four_bar, open_four_bar};
use std::{
    sync::atomic::{AtomicU64, Ordering},
    thread,
};

/// The largest error of a passive joint in degrees, over motor turns up to `reach`.
fn passive_error(case: &Case, model: &Mechanism, reach: f64) -> f64 {
    let error = |step: i32| {
        let turn = reach * f64::from(step) / 40.0;
        let truth = linkage(&case.design).joints(&[turn]);
        let mut positions = vec![0.0; model.joints.len()];
        positions[0] = model.actuation.terms[0].ratio * turn;
        let found = solve_passive(model, &positions);
        let apart = |joint: usize| {
            let turns = (found[joint] - truth[joint]) / std::f64::consts::TAU;
            360.0 * (turns - turns.round()).abs()
        };
        apart(1).max(apart(2))
    };
    (-40..=40).map(error).fold(0.0, f64::max)
}

/// What is learned of one machine, with a line that shows the details.
fn survey_one(
    design: ArmDesign,
    seed: u64,
    truth: Verdict,
    reach: f64,
    beside: &[f64],
) -> (Verdict, String) {
    let case = watch_from(design, seed, &turns(reach), beside);
    let (fit, model, verdict) = learn(&case);
    let stops = linkage(&case.design).stops[0];
    let whole = stops[1].min(-stops[0]);
    let mut line = format!(
        "seed {seed}: {verdict:?}, {:.2} px, rival {}, ratios {:.2?}, focal x{:.2}, apart {:.3?}, {:?}",
        fit.pixel_error,
        !fit.others.is_empty(),
        fit.ratios,
        fit.lenses[0].focal / case.cameras[0].lens.value.focal,
        fit.disagreement,
        (0..fit.solved.len()).filter_map(|j| fit.doubt(j)).next(),
    );
    if !model.loops.is_empty() && truth == Verdict::Closed {
        line += &format!(
            ", passive joints off by {:.2} deg where seen, {:.2} deg over the whole range",
            passive_error(&case, &model, reach),
            passive_error(&case, &model, whole)
        );
    }
    (verdict, line)
}

/// Learns the machines side by side, and counts those that are right, unknown and wrong.
fn survey(
    design: fn(u64) -> ArmDesign,
    truth: Verdict,
    reach: f64,
    seeds: std::ops::Range<u64>,
    beside: &[f64],
) -> [usize; 3] {
    let next = AtomicU64::new(seeds.start);
    let work = || {
        let mut counts = [0; 3];
        loop {
            let seed = next.fetch_add(1, Ordering::Relaxed);
            if seed >= seeds.end {
                return counts;
            }
            let (verdict, line) = survey_one(design(seed), seed, truth, reach, beside);
            println!("{truth:?}, reach {reach}, {line}");
            counts[match verdict {
                v if v == truth => 0,
                Verdict::Unknown => 1,
                _ => 2,
            }] += 1;
        }
    };
    let workers = thread::available_parallelism().map_or(1, |cores| cores.get().div_ceil(2));
    let counts = thread::scope(|scope| {
        let running: Vec<_> = (0..workers).map(|_| scope.spawn(work)).collect();
        let done = running.into_iter().map(|worker| worker.join().unwrap());
        done.fold([0; 3], |sum: [usize; 3], own| {
            std::array::from_fn(|i| sum[i] + own[i])
        })
    });
    println!("{truth:?}, reach {reach}: right, unknown, wrong {counts:?}");
    counts
}

#[test]
fn a_closed_linkage_is_told_from_gears() {
    let [right, _, wrong] = survey(four_bar, Verdict::Closed, 1.2, 0..12, &[0.0]);
    assert!(wrong == 0 && right >= 9, "{right} right, {wrong} wrong");
}

#[test]
fn gears_are_told_from_a_closed_linkage() {
    let [right, _, wrong] = survey(open_four_bar, Verdict::Geared, 1.2, 0..12, &[0.0]);
    assert!(wrong == 0 && right >= 9, "{right} right, {wrong} wrong");
}

/// The second camera sees some of these machines from the edge of their plane. The program may
/// then not know a machine on gears, but it must not state it wrongly.
#[test]
fn two_cameras_agree_on_a_loop() {
    let both = [0.0, -60.0];
    let closed = survey(four_bar, Verdict::Closed, 1.2, 0..4, &both);
    let geared = survey(open_four_bar, Verdict::Geared, 1.2, 0..4, &both);
    assert_eq!([closed[2], geared[2]], [0, 0], "wrong");
    assert_eq!(closed[0], 4, "loops that are known");
}

#[test]
#[ignore = "shows how the reach of the motor changes the answer"]
fn a_wider_reach_teaches_more() {
    let mut wrong = 0;
    // `REACH` picks one reach.
    let only: Option<f64> = std::env::var("REACH").ok().and_then(|r| r.parse().ok());
    let reaches = [0.3, 0.45, 0.8, 1.2].into_iter();
    for reach in reaches.filter(|reach| only.is_none_or(|only| only == *reach)) {
        wrong += survey(four_bar, Verdict::Closed, reach, 0..30, &[0.0])[2];
        wrong += survey(open_four_bar, Verdict::Geared, reach, 0..30, &[0.0])[2];
    }
    assert_eq!(wrong, 0);
}
