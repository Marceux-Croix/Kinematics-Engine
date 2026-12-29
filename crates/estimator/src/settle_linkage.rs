//! Chooses between a closed loop and a branch with gears, when one motor moves three or more
//! parts.
//!
//! Both are solved with all the data. The better one must win clearly. Otherwise the answer
//! keeps the other one as its rival, and the joints on which they differ are not known.

use crate::{
    Fit, Observations, Structure,
    init::{fine_options, rough_options},
    linkage_contest::{Contest, Machines, least},
    linkage_parts::{Parts, find_parts},
    mirror::settle_mirrors,
    solver::{fair_cost, solve},
};

/// The better machine must win by this many squared standard deviations, and by this share
/// of the whole error, because real tracks have errors that are not random.
const CLEAR_WIN: f64 = 25.0;
const CLEAR_SHARE: f64 = 0.03;
/// A crank whose first machines miss by more than this many times the least error is out.
const WORTH_MORE: f64 = 1.3;
const ENOUGH_POSES: usize = 30;
/// A motor that turned less than this, in radians, does not show how a linkage is connected.
/// In pictures, turns of 0.45 gave wrong answers with small errors.
const WIDE_ENOUGH: f64 = 0.7;

/// The machine as a loop or as a branch, whichever is better, not yet checked. `blank` holds
/// what is known of the camera and of the other joints. `None` when neither explains the parts better
/// than `best` does.
pub(crate) fn settle_linkage(
    best: Option<&Fit>,
    structure: &Structure,
    [seen, single]: [&Observations; 2],
    joint: usize,
    own: &[usize],
    noise: f64,
    blank: &Fit,
) -> Option<Fit> {
    // One camera is enough here, and the places of the others may not be known yet.
    let own: Vec<usize> = own
        .iter()
        .copied()
        .filter(|&t| single.tracks[t].camera == 0)
        .collect();
    // Each part that could be the crank gives its own machines. Only those that come near the
    // best one are worth a full search.
    let [few, few_single] = [seen, single].map(|data| thinned(data, joint));
    let contests: Vec<(Machines, Contest)> =
        find_parts(&few_single, joint, &own, structure, blank, noise)
            .into_iter()
            .map(|parts| Contest {
                seen: &few,
                parts,
                own: &own,
                noise,
            })
            .map(|contest| (contest.begin(), contest))
            .collect();
    let costs = contests.iter().filter_map(|(found, _)| least(found));
    let limit = costs.fold(f64::INFINITY, f64::min) * WORTH_MORE;
    let fine = fine_options(noise);
    let mut answers: Vec<(f64, Fit, Parts)> = vec![];
    for (found, contest) in contests {
        if least(&found).is_some_and(|cost| cost <= limit) {
            let found = contest.go_on(found).into_iter().flatten();
            let with_all = found.map(|(_, fit)| {
                let data = with_columns(seen, &fit);
                let fit = solve(fit, &data, &fine);
                (fair_cost(&fit, &data, &fine), fit, contest.parts.clone())
            });
            answers.extend(with_all);
        }
    }
    answers.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut answers = answers.into_iter();
    let (cost, mut fit, parts) = answers.next()?;
    if best.is_some_and(|best| fair_cost(best, seen, &fine) < cost) {
        return None;
    }
    let clear = clear_win(&fit, cost);
    let data = with_columns(seen, &fit);
    fit = settle_mirrors(fit, &data, &rough_options(noise), &fine);
    fit.has_unknown_part = parts.has_more(&fit, &own);
    let turns = parts.scene.amounts(1.0);
    fit.has_short_turn = turns.iter().all(|turn| turn.abs() < WIDE_ENOUGH);
    let rivals = answers.take_while(|(other, ..)| *other < cost + clear);
    fit.others.extend(rivals.map(|(_, rival, _)| rival));
    Some(fit)
}

/// The data with fewer poses, spread evenly over the turns of the motor of `joint`. The first
/// machines and the parts are found from few poses as well as from many.
fn thinned(seen: &Observations, joint: usize) -> Observations {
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

/// What the better of two answers must gain to be believed.
pub(crate) fn clear_win(fit: &Fit, cost: f64) -> f64 {
    (CLEAR_WIN * (fit.pixel_error / 1.177).powi(2)).max(CLEAR_SHARE * cost)
}

/// The data with one column for each joint that the answer has.
pub(crate) fn with_columns(seen: &Observations, fit: &Fit) -> Observations {
    let mut seen = seen.clone();
    for joint in seen.motor_count()..fit.screws.len() {
        let drives = &fit.structure.drives;
        let same =
            (0..joint).find(|&other| !drives[joint].is_empty() && drives[other] == drives[joint]);
        seen = match same {
            Some(original) => seen.with_copy_of(original),
            None => seen.with_still_motor(),
        };
    }
    seen
}
