//! Solves an answer again with facts from outside the pictures.
//!
//! What goes in: an answer, the observations and the `OutsideEvidence`. What comes out: the new
//! answer, the scale, and a verdict on each fact. The steps:
//!
//! - Solve from the pictures alone. This answer is the reference for everything after it.
//! - Solve with all facts (`choose_facts`). A fact does not fit when it is still far off, or when the pictures
//!   become clearly harder to explain. From the fact that causes most of the trouble, first
//!   single touches go out, and when this does not help, the whole fact. Then the calculation
//!   starts again from the pictures alone, until all remaining facts fit.
//! - Check each joint as `examine` does, with the facts in every part of the data. A joint that
//!   was in doubt counts as known only when the facts hold its own axis. When a joint that was
//!   known is now in doubt, the fact with the most trouble goes out too.

use crate::{
    Fit, Observations,
    answer::{compared, refine},
    choose_facts::{Chosen, Trial},
    fact_reach::held_axes,
    facts::{Facts, Pulls},
    init::fine_options,
    outside_evidence::{OutsideEvidence, Verdict, Verdicts},
    pixel_trust::overstated,
    solver::{Options, covariance, variance},
    usable::usable_facts,
    yardstick::Yardstick,
};
use serde::{Deserialize, Serialize};

/// An answer that was solved with measured facts.
#[derive(Clone, Debug)]
pub struct Assisted {
    /// `Fit::doubt` already takes into account how much the facts say about each joint.
    pub fit: Fit,
    /// The scale of `fit`. `None` when no length was given or none fits.
    pub scale: Option<Scale>,
    pub verdicts: Verdicts,
}

/// The real size of the machine.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Scale {
    /// Millimeters for each unit of length of the fit.
    pub millimeters_per_unit: f64,
    /// One standard deviation, from the error of the ruler and the uncertainty of the axes.
    pub deviation: f64,
}

/// Solves an earlier answer again with measured facts as extra evidence, and checks each joint.
/// Without a fact that can change the shape of the machine, the answer is the one of `examine`.
/// `noise` is the usual tracking error in pixels.
pub fn refine_with(
    fit: &Fit,
    seen: &Observations,
    noise: f64,
    evidence: &OutsideEvidence,
) -> Assisted {
    let alone = refine(fit, seen, noise);
    let prepared = usable_facts(evidence, &alone, seen);
    let mut numbers = 0..;
    let number_of: Vec<Option<usize>> = prepared
        .iter()
        .map(|fact| fact.is_ok().then(|| numbers.next().expect("it never ends")))
        .collect();
    let problems: Vec<Option<&str>> = prepared
        .iter()
        .map(|fact| fact.as_ref().err().copied())
        .collect();
    let as_joints = &fit.structure.as_joints(seen);
    let fine = fine_options(noise);
    let known = compared(alone, as_joints, &fine);
    let trust = overstated(&Fit {
        covariance: Some(covariance(&known, as_joints, &fine)),
        ..known.clone()
    });
    let facts = Facts::new(
        prepared.into_iter().flatten().collect(),
        Yardstick::new(&known),
        Pulls::against(variance(&known), trust),
    );
    let trial = Trial::new(&known, as_joints, &facts, noise, trust);
    let mut candidates: Vec<usize> = (0..facts.len()).collect();
    let (fit, used, kept) = loop {
        let Chosen { fit, used, kept } = trial.choose(&candidates);
        if used.equations() == 0 {
            break (known.clone(), used, kept);
        }
        let fit = checked(fit, &known, as_joints, &used);
        let loses = |joint: usize| known.doubt(joint).is_none() && fit.doubt(joint).is_some();
        if !(0..fit.screws.len()).any(loses) {
            break (fit, used, kept);
        }
        let worst = kept[trial.worst(&used)];
        candidates.retain(|&at| at != worst);
    };
    let verdict = |(number, problem): (Option<usize>, Option<&str>)| match number {
        None => Verdict::Unusable(problem.unwrap_or_default().into()),
        Some(at) => {
            let scale = used.scale(&fit).or_else(|| facts.scale_without(at, &fit));
            let misfit = facts.misfit(at, &fit, scale.map(|(scale, _)| scale));
            match kept.iter().position(|&kept| kept == at) {
                Some(place) => Verdict::Fits {
                    misfit: used.misfit(place, &fit, scale.map(|(scale, _)| scale)),
                    left_out: left_out(&facts, at, &used, place),
                },
                None if candidates.contains(&at) => Verdict::DoesNotFit(misfit),
                None => Verdict::Unsettles(misfit),
            }
        }
    };
    let mut verdicts = number_of.into_iter().zip(problems).map(verdict);
    let verdicts = Verdicts {
        lengths: verdicts.by_ref().take(evidence.lengths.len()).collect(),
        marks: verdicts.by_ref().take(evidence.marks.len()).collect(),
        surfaces: verdicts.by_ref().take(evidence.surfaces.len()).collect(),
        relations: verdicts.collect(),
    };
    Assisted {
        scale: scale(&fit, &used),
        fit,
        verdicts,
    }
}

/// Checks a machine that was solved with facts, with the same facts in every part of the data.
/// `known` is the answer from the pictures alone.
fn checked(fit: Fit, known: &Fit, seen: &Observations, facts: &Facts) -> Fit {
    let with = |facts| Options {
        facts: Some(facts),
        ..fine_options(fit.noise)
    };
    let mut fit = compared(fit.clone(), seen, &with(facts));
    // Here a fact counts with its own error, and is not said to be more exact than it is.
    let plain = facts.with_pulls(Pulls::all(variance(&fit)));
    fit.covariance = Some(covariance(&fit, seen, &with(&plain)));
    // An axis that stayed still in every part of the data cannot disagree there. It keeps what the
    // pictures alone showed.
    for joint in facts.still() {
        fit.disagreement[joint] = known.disagreement[joint];
    }
    let held = held_axes(&fit, seen, facts);
    // A fact that holds an axis does not depend on how large the part is in the pictures.
    for (is_small, is_held) in fit.too_small.iter_mut().zip(&held) {
        *is_small &= !is_held;
    }
    fit.unproven = unproven(known, &fit, &held);
    fit
}

/// Returns the numbers of the touches that `used` no longer has. The fact is at `at` in `all` and
/// at `place` in `used`.
fn left_out(all: &Facts, at: usize, used: &Facts, place: usize) -> Vec<usize> {
    let numbers = |facts: &Facts, at: usize| {
        facts
            .touches(at)
            .map_or(vec![], |touches| touches.numbers().to_vec())
    };
    let rest = numbers(used, place);
    let mut all = numbers(all, at);
    all.retain(|number| !rest.contains(number));
    all
}

/// Returns the scale with the uncertainty that the axes add to the one of the ruler.
fn scale(fit: &Fit, facts: &Facts) -> Option<Scale> {
    let (millimeters_per_unit, ruler) = facts.scale(fit)?;
    let slopes = facts.scale_slopes(fit);
    let of_axes = fit.covariance.as_ref().map_or(0.0, |covariance| {
        (&slopes * covariance * slopes.transpose())[(0, 0)]
    });
    Some(Scale {
        millimeters_per_unit,
        deviation: (ruler * ruler + of_axes.max(0.0)).sqrt(),
    })
}

/// Returns for each joint the doubt that it keeps from the answer without facts. This is so when
/// the facts ended the doubt without holding the axis of this joint. For example, a joint can
/// be in doubt only because most others were.
fn unproven(before: &Fit, after: &Fit, held: &[bool]) -> Vec<Option<&'static str>> {
    (0..held.len())
        .map(|joint| {
            let reason = before.doubt(joint);
            reason.filter(|_| after.doubt(joint).is_none() && !held[joint])
        })
        .collect()
}
