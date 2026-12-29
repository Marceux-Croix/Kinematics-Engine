//! Chooses between a closed loop and a branch with gears, when one motor moves three or more
//! parts.
//!
//! Both are solved with all the data. The better one must win clearly. Otherwise the answer
//! keeps the other one as its rival, and the joints on which they differ are not known.

use crate::{
    Fit, Observations, Structure,
    bodies::{Scene, group_of_link, moving_parts, on_plane, turning_part},
    init::{fine_options, rough_options},
    linkage::{Candidates, candidates},
    mirror::settle_mirrors,
    parallel::side_by_side,
    reassign::{place_again, reassign},
    same_part::join_same_parts,
    solver::{fair_cost, solve},
};

/// The better machine must win by this many squared standard deviations, and by this share
/// of the whole error, because real tracks have errors that are not random.
const CLEAR_WIN: f64 = 25.0;
const CLEAR_SHARE: f64 = 0.03;
const FEWEST_POSES: usize = 6;
const MOST_PARTS: usize = 3;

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
    let scene = Scene::new(single, joint, noise);
    if scene.poses.len() < FEWEST_POSES {
        return None;
    }
    // One camera is enough here, and the places of the others may not be known yet.
    let own: Vec<usize> = own
        .iter()
        .copied()
        .filter(|&t| single.tracks[t].camera == 0)
        .collect();
    let (crank_part, mut crank) = turning_part(blank, &scene, &own)?;
    let others: Vec<usize> = own
        .iter()
        .copied()
        .filter(|t| !crank_part.tracks.contains(t))
        .collect();
    let parts = moving_parts(&crank, &scene, &others);
    let mut parts = join_same_parts(&crank, &scene, parts);
    parts.truncate(MOST_PARTS);
    if parts.len() < 2 {
        return None;
    }
    crank
        .structure
        .link_of_track
        .clone_from(&structure.link_of_track);
    for track in 0..crank.points.len() {
        if structure.link_of_track[track] == Some(joint) && !crank_part.tracks.contains(&track) {
            crank.structure.link_of_track[track] = None;
            crank.points[track] = None;
        }
    }
    crank.carry(joint, &crank_part.tracks, &crank_part.motion.points, 1.0);
    let turns = scene.amounts(crank.ratios[joint]);
    let found = candidates(&crank, joint, &turns, &parts, noise);
    let finish = |start: &Fit| {
        let seen = with_columns(seen, start);
        let mut fit = solve(start.clone(), &seen, &rough_options(noise));
        for _ in 0..3 {
            if reassign(&mut fit, &seen, noise) == 0 {
                break;
            }
            fit = solve(fit, &seen, &rough_options(noise));
        }
        let fine = fine_options(noise);
        fit = solve(fit, &seen, &fine);
        // All machines are judged by the same points.
        let first = fit.screws.len() - parts.len();
        let links: Vec<usize> = std::iter::once(joint)
            .chain(first..fit.screws.len())
            .collect();
        let on_sight = |fit: &Fit, track: usize| {
            let pixel = seen.tracks[track].pixels[0]?;
            Some(on_plane(fit, joint, pixel))
        };
        for &track in &own {
            fit.structure.link_of_track[track].get_or_insert(joint);
        }
        place_again(&mut fit, &seen, &own, &links, on_sight, noise);
        let tied = solve(fit, &seen, &fine);
        let free = Fit {
            parallel: vec![],
            ..tied.clone()
        };
        let free = solve(free, &seen, &fine);
        let [tied_cost, free_cost] = [&tied, &free].map(|fit| fair_cost(fit, &seen, &fine));
        // Axes that are not quite parallel must show it clearly.
        if free_cost + clear_win(&free, free_cost) < tied_cost {
            (free_cost, free)
        } else {
            (tied_cost, tied)
        }
    };
    let cheapest = |starts: &[Fit]| {
        let solved = side_by_side(starts, finish).into_iter();
        solved.min_by(|a, b| a.0.total_cmp(&b.0))
    };
    let mut best_of = [cheapest(&found.closed), cheapest(&found.geared)];
    // The better answer shows the camera and the parts well, so all start from it again.
    let better = best_of
        .iter()
        .flatten()
        .min_by(|a, b| a.0.total_cmp(&b.0))?;
    let again = candidates_like(&better.1, &crank, &scene, parts.len(), noise);
    for (kept, starts) in best_of.iter_mut().zip([&again.closed, &again.geared]) {
        let second = cheapest(starts);
        if second
            .as_ref()
            .is_some_and(|new| kept.as_ref().is_none_or(|old| new.0 < old.0))
        {
            *kept = second;
        }
    }
    let [closed, geared] = best_of;
    let (chosen, rival) = match (closed, geared) {
        (Some(closed), Some(geared)) if closed.0 < geared.0 => (closed, Some(geared)),
        (Some(closed), Some(geared)) => (geared, Some(closed)),
        (Some(one), None) | (None, Some(one)) => (one, None),
        (None, None) => return None,
    };
    let (cost, mut fit) = chosen;
    let fine = fine_options(noise);
    if best.is_some_and(|best| fair_cost(best, seen, &fine) < cost) {
        return None;
    }
    let clear = clear_win(&fit, cost);
    let data = with_columns(seen, &fit);
    fit = settle_mirrors(fit, &data, &rough_options(noise), &fine);
    let left_out: Vec<usize> = own.into_iter().filter(|&t| !fit.uses(t)).collect();
    fit.has_unknown_part = !moving_parts(&crank, &scene, &left_out).is_empty();
    let rival = rival.filter(|(other, _)| *other < cost + clear);
    fit.others.extend(rival.map(|(_, rival)| rival));
    Some(fit)
}

/// The machines that would move much as `answer` does. `crank` is the start that `answer` came
/// from, with the crank alone.
fn candidates_like(
    answer: &Fit,
    crank: &Fit,
    scene: &Scene,
    parts: usize,
    noise: f64,
) -> Candidates {
    let data = with_columns(scene.seen, answer);
    let group = |link: usize| group_of_link(answer, &data, &scene.poses, scene.joint, link);
    let joint = scene.joint;
    let mut start = crank.clone();
    start.lenses.clone_from(&answer.lenses);
    start.screws[joint] = answer.screws[joint];
    start.ratios[joint] = answer.ratios[joint];
    let own = group(joint);
    for track in 0..start.points.len() {
        if start.structure.link_of_track[track] == Some(joint) {
            start.structure.link_of_track[track] = None;
            start.points[track] = None;
        }
    }
    start.carry(joint, &own.tracks, &own.motion.points, 1.0);
    let links = answer.screws.len();
    let followers: Vec<_> = (links - parts..links)
        .map(group)
        .filter(|group| !group.tracks.is_empty())
        .collect();
    let turns = scene.amounts(start.ratios[joint]);
    candidates(&start, joint, &turns, &followers, noise)
}

/// What the better of two answers must gain to be believed.
fn clear_win(fit: &Fit, cost: f64) -> f64 {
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
