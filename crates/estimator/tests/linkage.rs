//! Learns closed linkages, and the open machines that look like them.

mod common;

use common::{Case, linkage::*};
use mechanism::{Mechanism, solve_passive};
use sim::{ArmDesign, four_bar, open_four_bar};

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

fn survey(design: fn(u64) -> ArmDesign, truth: Verdict, reach: f64, seeds: u64) -> [usize; 3] {
    let mut counts = [0; 3];
    for seed in 0..seeds {
        let case = watch_linkage(design(seed), seed, &turns(reach));
        let (fit, model, verdict) = learn(&case);
        let stops = linkage(&case.design).stops[0];
        let whole = stops[1].min(-stops[0]);
        print!(
            "seed {seed}: {verdict:?}, {:.2} px, rival {}, ratios {:.2?}, focal x{:.2}, apart {:.3?}, {:?}",
            fit.pixel_error,
            !fit.others.is_empty(),
            fit.ratios,
            fit.lenses[0].focal / case.cameras[0].lens.value.focal,
            fit.disagreement,
            (0..fit.solved.len()).filter_map(|j| fit.doubt(j)).next(),
        );
        if !model.loops.is_empty() && truth == Verdict::Closed {
            print!(
                ", passive joints off by {:.2} deg where seen, {:.2} deg over the whole range",
                passive_error(&case, &model, reach),
                passive_error(&case, &model, whole)
            );
        }
        println!();
        counts[match verdict {
            v if v == truth => 0,
            Verdict::Unknown => 1,
            _ => 2,
        }] += 1;
    }
    println!("{truth:?}, reach {reach}: right, unknown, wrong {counts:?}");
    counts
}

#[test]
fn a_closed_linkage_is_told_from_gears() {
    let [right, _, wrong] = survey(four_bar, Verdict::Closed, 1.2, 12);
    assert!(wrong == 0 && right >= 9, "{right} right, {wrong} wrong");
}

#[test]
fn gears_are_told_from_a_closed_linkage() {
    let [right, _, wrong] = survey(open_four_bar, Verdict::Geared, 1.2, 12);
    assert!(wrong == 0 && right >= 9, "{right} right, {wrong} wrong");
}

#[test]
#[ignore = "shows how the reach of the motor changes the answer"]
fn a_wider_reach_teaches_more() {
    let mut wrong = 0;
    for reach in [0.3, 0.45, 0.8, 1.2] {
        wrong += survey(four_bar, Verdict::Closed, reach, 30)[2];
        wrong += survey(open_four_bar, Verdict::Geared, reach, 30)[2];
    }
    assert_eq!(wrong, 0);
}
