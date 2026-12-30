//! Finds the ends of the joints of a learned model as the search for the limits does, without
//! moving a simulated motor.

use super::{contact::clearance, saved::Saved, touch::Touch};
use mechanism::Mechanism;
use motion::{ContactChecker, Surroundings};

/// Step of the search, in radians. The real search looks this far ahead.
const STEP: f64 = 0.04;
/// The search ends this far from the start, in radians.
const FARTHEST: f64 = 3.0;

/// The design with only the ranges that the search can reach from the start.
pub fn within_search(design: &Mechanism, start: &[f64]) -> Mechanism {
    let mut design = design.clone();
    for (joint, start) in design.joints.iter_mut().zip(start) {
        let [low, high] = joint.range.value;
        joint.range.value = [low.max(start - FARTHEST), high.min(start + FARTHEST)];
    }
    design
}

/// Turns each joint alone from the start until it meets its true end, its parts truly touch, or
/// the contact check says no. Gives the model the ranges found. Returns which share of the true
/// ranges that is.
pub fn find_ends(saved: &Saved, model: &mut Mechanism, design: &Mechanism, touch: &Touch) -> f64 {
    let nothing = Surroundings::default();
    let (mut found, mut whole) = (0.0, 0.0);
    for joint in 0..model.joints.len() {
        let now = model.clone();
        let checker = ContactChecker::new(&now, &nothing, clearance(&now));
        let start = vec![0.0; now.joints.len()];
        let goes = |position: f64| {
            let mut next = start.clone();
            next[joint] = position;
            let Some(truth) = saved.learned_to_true(design, &next) else {
                return [false; 2];
            };
            let mut inside = truth.iter().zip(&design.joints);
            let possible = inside.all(|(at, joint)| {
                let [low, high] = joint.range.value;
                (low - 1e-6..=high + 1e-6).contains(at)
            });
            [possible, checker.is_free(&next)]
        };
        let ends = [-STEP, STEP].map(|step| {
            let steps = (1..=(FARTHEST / STEP) as usize).map(|count| count as f64 * step);
            let possible = steps.take_while(|at| goes(*at)[0]);
            let mut allowed = 0.0;
            let mut end = 0.0;
            let mut refused = false;
            for at in possible {
                let mut next = start.clone();
                next[joint] = at;
                let truth = saved.learned_to_true(design, &next).expect("asked before");
                if !touch.pairs_at(&truth).is_empty() {
                    break;
                }
                end = at;
                refused |= !goes(at)[1];
                if !refused {
                    allowed = at;
                }
            }
            [allowed, end]
        });
        let [low, high] = ends;
        found += high[0] - low[0];
        whole += high[1] - low[1];
        let range = &mut model.joints[joint].range.value;
        *range = [range[0].min(low[0]), range[1].max(high[0])];
    }
    found / whole
}
