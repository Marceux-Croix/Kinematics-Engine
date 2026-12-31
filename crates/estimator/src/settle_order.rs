//! Compares an answer with the ones in which two neighboring joints change places.
//!
//! What goes in: a solved answer. What comes out: the best order of the joints, and the answers
//! with another order that explain the pictures nearly as well. The quick search (`order`)
//! compares orders without solving them again. When the axes and the points come from a poor
//! start, a wrong order can win there. The solver then fits the axes to the wrong order, and
//! the quick search does not come back, because every other order first looks worse. So each
//! order is solved here on its own before it is compared.

use crate::{
    Fit, Observations,
    best_branches::with_branch,
    init::{fine_options, options, place_missing_points, rough_options},
    mirror::{only_branch, without_others},
    order::swapped,
    parallel::side_by_side,
    reassign::reassign,
    solver::{Free, fair_cost, solve},
};

/// The better order must win by this many squared standard deviations of the pixel error.
const CLEAR_WIN: f64 = 12.0;
/// It must also lower the error by this share, because the errors of real tracks are not all
/// random. In 25 recordings of arms with learned joints, every other order was worse by at least
/// 3%.
const CLEAR_SHARE: f64 = 0.01;

/// An answer in which a joint and its carrier changed places, solved again.
struct Swap {
    /// The joint on the base that carries both.
    base: usize,
    /// The answer with the other order.
    fit: Fit,
    /// How much higher its error is, in units of a clear win. Below -1 it is clearly better,
    /// and between -1 and 1 the pictures do not tell which order is right.
    lead: f64,
}

/// Changes the order of neighboring joints as long as this clearly lowers the error. Returns the
/// best answer, and an answer for each change of two neighbors that the pictures do not rule
/// out. A closed ring holds its parts in their order, so it stays as it is.
pub(crate) fn settle_order(mut fit: Fit, seen: &Observations) -> (Fit, Vec<Fit>) {
    // Each round lowers the error, so the search ends by itself. The limit only bounds the time.
    let mut rounds = 0..fit.screws.len();
    loop {
        let swaps = swaps(&fit, seen);
        let better = rounds.next().and_then(|_| with_best(&fit, &swaps, seen));
        match better {
            Some(better) => fit = better,
            None => {
                let open = swaps.into_iter().filter(|swap| swap.lead < 1.0);
                return (fit, open.map(|swap| swap.fit).collect());
            }
        }
    }
}

/// Returns the answer for each change of a joint with its carrier that a quick look does not
/// rule out.
fn swaps(fit: &Fit, seen: &Observations) -> Vec<Swap> {
    let is_free = |joint: usize| {
        let mut tied = fit.parallel.iter().flatten();
        fit.solved[joint] && !tied.any(|&other| other == joint)
    };
    let joints: Vec<usize> = (0..fit.screws.len())
        .filter(|_| fit.pins.is_empty())
        .filter(|&joint| is_free(joint) && fit.structure.parent[joint].is_some_and(is_free))
        .collect();
    let swaps = side_by_side(&joints, |&joint| swap(fit, seen, joint));
    swaps.into_iter().flatten().collect()
}

/// Lets a joint and its carrier change places, solves both orders and compares them. `None`
/// when a part of the poses already rules the other order out, which takes much less time. On a
/// machine with branches, the points of one branch decide alone for the same reason.
fn swap(fit: &Fit, seen: &Observations, joint: usize) -> Option<Swap> {
    /// The quick look must be won by this many times a clear win.
    const RULED_OUT: f64 = 5.0;
    let branch = only_branch(fit, seen, joint);
    let seen = branch.as_ref().unwrap_or(seen);
    let own = without_others(fit);
    let mut starts = vec![turned_around(&own, joint)?];
    if let Some(few) = some_poses(seen) {
        let other = solved_again(starts[0].clone(), &few);
        let quick = lead(&own, &other, &few);
        if quick > RULED_OUT {
            return None;
        }
        // The axes of the start belong to the other order, so the solution with all poses can run
        // away from it. The answer of the quick look is then the better start.
        starts.push(other);
    }
    let own = match &branch {
        Some(_) => solve(own, seen, &fine_options(fit.noise)),
        None => own,
    };
    let (_, other) = best_from(&starts, seen)?;
    Some(Swap {
        base: fit.structure.chain(joint)[0],
        lead: lead(&own, &other, seen),
        fit: other,
    })
}

/// Solves again from each start. Returns the answer with the lowest error, and this error.
fn best_from(starts: &[Fit], seen: &Observations) -> Option<(f64, Fit)> {
    let solved = side_by_side(starts, |start| solved_again(start.clone(), seen));
    let solved = solved.into_iter().map(|fit| (cost(&fit, seen), fit));
    solved.min_by(|a, b| a.0.total_cmp(&b.0))
}

/// Returns every third pose, or `None` when that is too few for a quick look.
fn some_poses(seen: &Observations) -> Option<Observations> {
    const FEWEST: usize = 40;
    let poses = seen.motors.len();
    (poses >= 3 * FEWEST).then(|| seen.only_poses((1..poses).step_by(3)))
}

/// Returns how much higher the error of the other answer is, in units of a clear win.
fn lead(own: &Fit, other: &Fit, seen: &Observations) -> f64 {
    let [own_cost, other_cost] = [own, other].map(|fit| cost(fit, seen));
    let noise = (own.pixel_error.min(other.pixel_error) / 1.177).powi(2);
    let clear = (CLEAR_WIN * noise).max(CLEAR_SHARE * own_cost.min(other_cost));
    // Two answers without any error are equally good, and not a division by zero.
    (other_cost - own_cost) / clear.max(f64::MIN_POSITIVE)
}

/// Returns the error by which orders are compared.
fn cost(fit: &Fit, seen: &Observations) -> f64 {
    fair_cost(fit, seen, &fine_options(fit.noise))
}

/// Returns the answer with a joint and its carrier in the other order. It is only a start and
/// must be solved again. `None` for a joint on the base.
fn turned_around(fit: &Fit, joint: usize) -> Option<Fit> {
    let carrier = fit.structure.parent[joint]?;
    let mut other = Fit {
        covariance: None,
        ..fit.clone()
    };
    other.structure.parent = swapped(&fit.structure.parent, joint)?;
    // The points beyond both joints must stay there, and the carrier is now the outer one.
    for link in &mut other.structure.link_of_track {
        *link = link.map(|link| if link == joint { carrier } else { link });
    }
    Some(other)
}

/// Solves an answer whose order changed. The points may change their links between the steps.
fn solved_again(fit: Fit, seen: &Observations) -> Fit {
    /// Most rounds in which points may change their links.
    const ROUNDS: usize = 5;
    /// A round that lowers the error by less than this share is the last one.
    const ENOUGH: f64 = 0.01;
    let noise = fit.noise;
    let mut fit = solve(fit, seen, &rough_options(noise));
    reassign(&mut fit, seen, noise);
    fit = solve(fit, seen, &options(noise, 25, 1.0, Free::Everything));
    let mut before = cost(&fit, seen);
    for _ in 0..ROUNDS {
        let mut next = fit.clone();
        place_missing_points(&mut next, seen);
        reassign(&mut next, seen, noise);
        next = solve(next, seen, &fine_options(noise));
        let after = cost(&next, seen);
        if after < before {
            fit = next;
        }
        if after > (1.0 - ENOUGH) * before {
            break;
        }
        before = after;
    }
    fit
}

/// Returns the answer with the clearly better order on each branch, solved with all data.
/// `None` when no order is clearly better.
fn with_best(fit: &Fit, swaps: &[Swap], seen: &Observations) -> Option<Fit> {
    let mut better: Vec<&Swap> = swaps.iter().filter(|swap| swap.lead < -1.0).collect();
    better.sort_by(|a, b| a.lead.total_cmp(&b.lead));
    let mut mixed = without_others(fit);
    let mut done = vec![];
    for swap in better {
        if !done.contains(&swap.base) {
            mixed = with_branch(&mixed, &swap.fit, swap.base);
            done.push(swap.base);
        }
    }
    if done.is_empty() {
        return None;
    }
    // A branch that was solved alone may have moved the cameras, so its axes can be out of
    // place among the others. The axes from before the change are then the better start.
    let kept = Fit {
        structure: mixed.structure.clone(),
        covariance: None,
        ..without_others(fit)
    };
    let (after, best) = best_from(&[mixed, kept], seen)?;
    (after < cost(fit, seen)).then_some(best)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        Track,
        residuals::{Motions, predicted},
        test_arm::{JOINTS, arm},
    };

    /// What a camera sees of the arm, with small errors: each joint alone, and then all together
    /// when `mixed` is set.
    fn film(fit: &Fit, mixed: bool) -> Observations {
        let mut motors = vec![vec![0.0; JOINTS]];
        for joint in 0..JOINTS {
            for step in [-0.5, -0.3, 0.3, 0.5] {
                let mut pose = vec![0.0; JOINTS];
                pose[joint] = step;
                motors.push(pose);
            }
        }
        let turn = |pose: usize, joint: usize| 0.6 * ((pose * (2 * joint + 3)) as f64).sin();
        let poses = if mixed { 1..30 } else { 0..0 };
        motors.extend(poses.map(|pose| (0..JOINTS).map(|joint| turn(pose, joint)).collect()));
        let mut seen = Observations {
            picture_sizes: vec![[1280.0, 720.0]],
            motors,
            tracks: vec![Track::new(0, vec![]); fit.points.len()],
        };
        let motions = Motions::new(fit, &seen);
        let pixel = |track: usize, pose: usize| {
            let there = predicted(fit, &seen, &motions, track, pose)?;
            let slip = |by: usize| 0.2 * ((track * 31 + pose * by) as f64).sin();
            Some([there.x + slip(17), there.y + slip(23)])
        };
        let tracks = (0..fit.points.len()).map(|track| {
            let pixels = (0..seen.motors.len()).map(|pose| pixel(track, pose));
            Track::new(0, pixels.collect())
        });
        let tracks = tracks.collect();
        seen.tracks = tracks;
        seen
    }

    /// The arm after its solution with a joint and its carrier in the wrong order.
    fn stuck(joint: usize, seen: &Observations) -> Fit {
        solved_again(turned_around(&arm(), joint).unwrap(), seen)
    }

    #[test]
    fn a_wrong_order_that_was_already_solved_is_put_right() {
        let seen = film(&arm(), true);
        for joint in 1..JOINTS {
            let wrong = stuck(joint, &seen);
            assert_ne!(wrong.structure.parent, arm().structure.parent);
            let (fit, others) = settle_order(wrong, &seen);
            assert_eq!(
                fit.structure.parent,
                arm().structure.parent,
                "joint {joint}"
            );
            assert!(others.is_empty(), "joint {joint}: {}", others.len());
        }
    }

    #[test]
    fn a_solution_that_runs_away_does_not_hide_a_better_start() {
        let seen = film(&arm(), true);
        // A start without any solved joint never explains the pictures.
        let mut lost = arm();
        lost.solved.fill(false);
        let error = |start: &Fit| best_from(std::slice::from_ref(start), &seen).unwrap().0;
        let (lowest, _) = best_from(&[lost.clone(), arm()], &seen).unwrap();
        assert!(error(&lost) > 10.0 * lowest);
        assert_eq!(lowest, error(&arm()));
    }

    #[test]
    fn a_right_answer_stays_as_it_is() {
        let seen = film(&arm(), true);
        let right = solve(arm(), &seen, &fine_options(0.4));
        let (fit, others) = settle_order(right.clone(), &seen);
        assert_eq!(fit.structure, right.structure);
        assert_eq!(fit.points, right.points);
        assert!(others.is_empty());
    }

    #[test]
    fn an_order_that_no_picture_shows_stays_open() {
        // Without mixed poses, only points between two joints tell which one carries the other.
        let between = 2;
        let mut seen = film(&arm(), false);
        let mut fit = arm();
        for (track, link) in arm().structure.link_of_track.iter().enumerate() {
            if *link == Some(between) {
                seen.tracks[track].pixels.fill(None);
                fit.points[track] = None;
                fit.structure.link_of_track[track] = None;
            }
        }
        let fit = solve(fit, &seen, &fine_options(0.4));
        let (fit, others) = settle_order(fit, &seen);
        let orders: Vec<_> = others.iter().map(|one| &one.structure.parent).collect();
        let open = swapped(&fit.structure.parent, between + 1).unwrap();
        assert_eq!(orders, [&open]);
    }

    #[test]
    fn axes_that_are_tied_together_keep_their_order() {
        let seen = film(&arm(), true);
        let mut tied = arm();
        tied.parallel = (1..JOINTS).map(|joint| [joint - 1, joint]).collect();
        assert!(swaps(&tied, &seen).is_empty());
    }

    #[test]
    fn answers_without_any_error_are_equally_good() {
        let seen = Observations {
            tracks: vec![],
            ..film(&arm(), false)
        };
        let mut fit = arm();
        fit.points.clear();
        fit.structure.link_of_track.clear();
        fit.pixel_error = 0.0;
        assert!(lead(&fit, &fit, &seen).abs() < 1.0);
    }
}
