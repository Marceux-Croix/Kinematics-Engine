//! Puts one answer together from the best branches of several answers.
//!
//! A branch is a joint on the base with all that it carries, for example a finger. Every branch
//! can settle at a wrong place on its own. With several branches, hardly any start is right for
//! all of them, but for most branches some start is right.

use crate::{
    Fit, Observations,
    residuals::Motions,
    solver::{Options, fair_cost, solve, track_cost},
};

/// A branch of another answer is tried when its error is lower than this share of the present
/// one.
const CLEARLY_LOWER: f64 = 0.8;

/// Returns the best answer, with branches from the others where they lower the total error.
/// `answers` come with their errors and hold the same tracks. `None` when the list is empty.
pub(crate) fn combine(
    mut answers: Vec<(f64, Fit)>,
    seen: &Observations,
    options: &Options,
) -> Option<Fit> {
    answers.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut answers = answers.into_iter();
    let (mut cost, mut best) = answers.next()?;
    let bases = (0..best.screws.len()).filter(|&joint| best.structure.parent[joint].is_none());
    let bases: Vec<usize> = bases.collect();
    if bases.len() < 2 {
        return Some(best);
    }
    let others: Vec<Fit> = answers.map(|(_, fit)| fit).collect();
    for base in bases {
        let own = branch_cost(&best, seen, base, options);
        let better = others
            .iter()
            .filter(|other| members(other, base) == members(&best, base))
            .map(|other| (branch_cost(other, seen, base, options), other))
            .filter(|(other, _)| *other < CLEARLY_LOWER * own)
            .min_by(|a, b| a.0.total_cmp(&b.0));
        if let Some((_, other)) = better {
            let mixed = solve(with_branch(&best, other, base), seen, options);
            let mixed_cost = fair_cost(&mixed, seen, options);
            if mixed_cost < cost {
                (cost, best) = (mixed_cost, mixed);
            }
        }
    }
    Some(best)
}

/// Returns the joints on the branch that starts at joint `base`.
fn members(fit: &Fit, base: usize) -> Vec<usize> {
    let on_branch = |&joint: &usize| fit.structure.chain(joint)[0] == base;
    (0..fit.screws.len()).filter(on_branch).collect()
}

/// Returns the pixel error of all points on a branch. A point that the answer does not use
/// costs as much as a bad one.
fn branch_cost(fit: &Fit, seen: &Observations, base: usize, options: &Options) -> f64 {
    let motions = Motions::new(fit, seen);
    let on_branch = |&track: &usize| {
        let link = fit.structure.link_of_track[track];
        link.is_some_and(|link| fit.structure.chain(link)[0] == base)
    };
    (0..fit.points.len())
        .filter(on_branch)
        .map(|track| match fit.uses(track) {
            true => track_cost(fit, seen, &motions, track, options.robust),
            false => {
                let sightings = seen.tracks[track].pixels.iter().flatten().count();
                sightings as f64 * options.loss(3.0 * options.robust)
            }
        })
        .sum()
}

/// Returns the answer with one branch taken from another answer for the same points.
pub(crate) fn with_branch(fit: &Fit, other: &Fit, base: usize) -> Fit {
    let near = members(fit, base);
    let mut mixed = Fit {
        covariance: None,
        ..fit.clone()
    };
    for &joint in &near {
        mixed.screws[joint] = other.screws[joint];
        mixed.ratios[joint] = other.ratios[joint];
        mixed.solved[joint] = other.solved[joint];
        mixed.structure.parent[joint] = other.structure.parent[joint];
    }
    for track in 0..fit.points.len() {
        let link = fit.structure.link_of_track[track];
        if link.is_some_and(|link| near.contains(&link)) {
            mixed.points[track] = other.points[track];
            mixed.structure.link_of_track[track] = other.structure.link_of_track[track];
        }
    }
    mixed
}
