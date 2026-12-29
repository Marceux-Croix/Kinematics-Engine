//! Chooses between a closed loop and a branch with gears, when one motor moves three or more
//! parts.
//!
//! Both are solved with all the data. The better one must win clearly. Otherwise the answer
//! keeps the other one as its rival, and the joints on which they differ are not known.

use crate::{
    Fit, Observations, Structure,
    bodies::{Group, NEAR, Scene, group_of_link, moving_parts, on_plane, turning_part},
    dolly::dolly,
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
const FEWEST_PARTS: usize = 2;
const MOST_PARTS: usize = 3;
/// A few tracks that drift alike look like a part of their own. A third follower has at least
/// this share of the points that the motor moves.
const THIRD_SHARE: f64 = 0.15;
/// When this share of the points still moves as one part that no joint explains, the machine
/// is not known.
const UNKNOWN_SHARE: f64 = 0.1;
/// Every kind of machine is also started this many times as far away.
const DISTANCES: [f64; 4] = [0.5, 0.7, 1.4, 2.0];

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
    let Parts {
        scene,
        crank_part,
        mut crank,
        followers: parts,
    } = NEAR
        .into_iter()
        .find_map(|near| find_parts(Scene::new(single, joint, noise, near), blank, &own))?;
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
    let better_of = |best: &mut [Option<(f64, Fit)>; 2], starts: [&[Fit]; 2]| {
        for (kept, starts) in best.iter_mut().zip(starts) {
            let found = cheapest(starts);
            let is_better = |new: &(f64, Fit)| kept.as_ref().is_none_or(|old| new.0 < old.0);
            if found.as_ref().is_some_and(is_better) {
                *kept = found;
            }
        }
    };
    let mut best_of = [cheapest(&found.closed), cheapest(&found.geared)];
    // The better answer shows the camera and the parts well, so all start from it again.
    let from_the_better = |best: &mut [Option<(f64, Fit)>; 2]| {
        let better = best.iter().flatten().min_by(|a, b| a.0.total_cmp(&b.0));
        if let Some((_, fit)) = better {
            let again = candidates_like(fit, &crank, &scene, parts.len(), noise);
            better_of(best, [&again.closed, &again.geared]);
        }
    };
    from_the_better(&mut best_of);
    let from_elsewhere = |best: &Option<(f64, Fit)>| -> Vec<Fit> {
        let starts = |(_, fit): &(f64, Fit)| DISTANCES.map(|factor| dolly(fit, factor));
        best.iter().flat_map(starts).collect()
    };
    let starts = best_of.each_ref().map(from_elsewhere);
    better_of(&mut best_of, [&starts[0], &starts[1]]);
    from_the_better(&mut best_of);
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
    let left_out: Vec<usize> = own.iter().copied().filter(|&t| !fit.uses(t)).collect();
    fit.has_unknown_part = moving_parts(&crank, &scene, &left_out)
        .iter()
        .any(|part| is_share(part, UNKNOWN_SHARE, &own));
    let rival = rival.filter(|(other, _)| *other < cost + clear);
    fit.others.extend(rival.map(|(_, rival)| rival));
    Some(fit)
}

fn is_share(part: &Group, share: f64, own: &[usize]) -> bool {
    part.tracks.len() as f64 >= share * own.len() as f64
}

/// The rigid parts that one motor moves.
struct Parts<'a> {
    scene: Scene<'a>,
    crank_part: Group,
    crank: Fit,
    followers: Vec<Group>,
}

fn find_parts<'a>(scene: Scene<'a>, blank: &Fit, own: &[usize]) -> Option<Parts<'a>> {
    if scene.poses.len() < FEWEST_POSES {
        return None;
    }
    let (crank_part, crank) = turning_part(blank, &scene, own)?;
    let others: Vec<usize> = own
        .iter()
        .copied()
        .filter(|t| !crank_part.tracks.contains(t))
        .collect();
    let followers = moving_parts(&crank, &scene, &others);
    let mut followers = join_same_parts(&crank, &scene, followers);
    let is_large = |index: usize| is_share(&followers[index], THIRD_SHARE, own);
    let count = (FEWEST_PARTS..MOST_PARTS.min(followers.len()))
        .find(|&index| !is_large(index))
        .unwrap_or(MOST_PARTS);
    followers.truncate(count);
    (followers.len() >= FEWEST_PARTS).then_some(Parts {
        scene,
        crank_part,
        crank,
        followers,
    })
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
