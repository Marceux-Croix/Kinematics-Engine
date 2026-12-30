//! Finds the machines that explain best what one camera saw of a linkage.
//!
//! What goes in: the observations with this camera first, and the points that one motor moves.
//! What comes out: machines with a closed ring and machines with gears, the best first. To save
//! time, the parts and the first machines come from a few poses, and only machines that come
//! near the best one are solved with all poses.

use crate::{
    Fit, Observations, Structure,
    init::fine_options,
    linkage_contest::{Contest, Machines, least},
    linkage_parts::{Parts, find_parts},
    second_view::level,
    settle_linkage::{clear_win, with_columns},
    solver::{fair_cost, solve},
    wild_points::without_wild_points,
};

/// A crank is given up when its first machines have more than this many times the least error.
const WORTH_MORE: f64 = 1.3;
/// This many poses are enough for the first machines.
const ENOUGH_POSES: usize = 30;

/// A machine with its error, and the parts from which it was built.
#[derive(Clone)]
pub(crate) struct Answer<'a> {
    pub cost: f64,
    pub fit: Fit,
    pub parts: Parts<'a>,
}

/// Returns the machines that the first camera shows, best first, and all parts that were tried.
/// `seen` has all the data, `few` has fewer poses, and `few_single` has poses in which the
/// motor moves alone. `own` are the points of this camera that the motor moves. Another camera
/// may tell later which of the parts are right.
pub(crate) fn answers<'a>(
    [seen, few, few_single]: [&'a Observations; 3],
    joint: usize,
    own: &'a [usize],
    structure: &Structure,
    blank: &Fit,
    noise: f64,
) -> (Vec<Answer<'a>>, Vec<Parts<'a>>) {
    // Each part that could be the crank gives machines of its own. A full search is worth its
    // time only for those that come near the best one.
    let parts = find_parts(few_single, joint, own, structure, blank, noise);
    let contests: Vec<(Machines, Contest)> = parts
        .iter()
        .cloned()
        .map(|parts| Contest {
            seen: few,
            parts,
            own,
            noise,
        })
        .map(|contest| (contest.begin(), contest))
        .collect();
    let costs = contests.iter().filter_map(|(found, _)| least(found));
    let limit = costs.fold(f64::INFINITY, f64::min) * WORTH_MORE;
    let mut answers = vec![];
    for (found, contest) in contests {
        if least(&found).is_some_and(|cost| cost <= limit) {
            let found = contest.go_on(found);
            let again = contest.once_more(&found, structure);
            for (contest, found) in again.into_iter().chain([(contest, found)]) {
                let fits = found.into_iter().flatten().map(|(_, fit)| fit);
                answers.extend(fits.map(|fit| with_all(fit, seen, &contest.parts, noise)));
            }
        }
    }
    answers.sort_by(|a: &Answer, b| a.cost.total_cmp(&b.cost));
    (answers, parts)
}

/// Solves a machine with all poses. Its axes stay parallel unless the pictures clearly show
/// that they are not.
pub(crate) fn with_all<'a>(
    fit: Fit,
    seen: &Observations,
    parts: &Parts<'a>,
    noise: f64,
) -> Answer<'a> {
    let fine = fine_options(noise);
    let data = with_columns(seen, &fit);
    let fit = level(solve(fit, &data, &fine), &data);
    let fit = without_wild_points(fit).with_near_places();
    let tied = solve(fit, &data, &fine);
    let free = Fit {
        parallel: vec![],
        ..tied.clone()
    };
    let free = solve(free, &data, &fine);
    let [tied, free] = [tied, free].map(|fit| level(fit, &data));
    let [tied_cost, free_cost] = [&tied, &free].map(|fit| fair_cost(fit, &data, &fine));
    let (cost, fit) = if free_cost + clear_win(&free, free_cost) < tied_cost {
        (free_cost, free)
    } else {
        (tied_cost, tied)
    };
    Answer {
        cost,
        fit,
        parts: parts.clone(),
    }
}

/// Returns the data with fewer poses, spread evenly over the turns of the motor of `joint`.
/// Data with few poses comes back unchanged.
pub(crate) fn thinned(seen: &Observations, joint: usize) -> Observations {
    let mut order: Vec<usize> = (1..seen.motors.len()).collect();
    if order.len() < ENOUGH_POSES {
        return seen.clone();
    }
    let turn = |pose: usize| seen.moved(pose, joint);
    order.sort_by(|a, b| turn(*a).total_cmp(&turn(*b)));
    let last = (order.len() - 1) as f64;
    let spread = (0..ENOUGH_POSES).map(|n| n as f64 * last / (ENOUGH_POSES - 1) as f64);
    seen.only_poses(spread.map(|at| order[at.round() as usize]))
}
