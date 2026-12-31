//! Finds a first answer when nothing is known about the cameras. The kind of each joint (turn
//! or slide) is given.
//!
//! What goes in: the observations and the `Structure` (which motor moves what). What comes out:
//! a `Fit` that is usually near the right one. A calculation of this kind can settle on a wrong
//! answer from a poor start, so the start is built step by step. First comes the joint that
//! moves the most points, from many axis directions. Its points then have places in space, and
//! each further joint is found from them. This runs once for each camera and for each of
//! several guesses of the focal length, and the answers with the lowest error are kept. Then
//! the cameras are joined, and points and joints that were left out get another chance.

use crate::{
    Fit, FitError, Observations, Screw, Structure, Track,
    axis_start::{best_axis, place_on_rays},
    best_branches::combine,
    cameras::join,
    mirror::settle_mirrors,
    order::improve_order,
    parallel::side_by_side,
    promising::is_promising,
    reassign::reassign,
    solver::{Free, Options, fair_cost, solve},
    structure::responses_to,
};
use mechanism::{JointKind, Lens};
use nalgebra::{Isometry3, Point3, Vector3};

/// Focal lengths to try, as multiples of the picture width. Their views go from about 100
/// degrees to about 28 degrees.
const FOCAL_GUESSES: [f64; 4] = [0.42, 0.75, 1.2, 2.0];
/// Focal length of a usual webcam, as a multiple of the picture width.
const USUAL_FOCAL: f64 = 0.95;
/// An axis cannot be found from fewer points than this.
pub(crate) const FEWEST_POINTS: usize = 4;

/// The lens from which each camera starts.
#[derive(Clone, Copy, PartialEq)]
enum Start {
    /// The best one of several guesses.
    AnyLens,
    /// That of a usual webcam, which does not change until the cameras are joined.
    UsualLens,
}

/// Runs the whole search and returns the best answer. With `geared` every joint has a free gear
/// ratio, otherwise every turning joint turns as far as its motor. `single` has poses in which
/// each motor moves alone. `noise` is the usual tracking error in pixels.
pub(crate) fn solve_all(
    seen: &Observations,
    single: &Observations,
    structure: &Structure,
    noise: f64,
    geared: bool,
) -> Result<Fit, FitError> {
    let from = |start| solve_from(start, [seen, single], structure, noise, geared);
    let answer = from(Start::AnyLens);
    let is_fine = |fit: &Fit| fit.lenses.len() == 1 || !fit.has_unusual_lens();
    if answer.as_ref().is_ok_and(is_fine) {
        return answer;
    }
    // On small parts, one camera alone hardly shows its lens. A wrong lens then makes the
    // places of the cameras wrong too, and no small step corrects that. So the search runs
    // again from a usual lens. Its error can be larger at first, because a wrong lens hides other
    // faults. So an unusual lens counts only when it explains the pictures.
    let cost = |fit: &Fit| fair_cost(fit, seen, &fine_options(noise));
    match (answer, from(Start::UsualLens)) {
        (Ok(any), Ok(usual))
            if cost(&usual) < cost(&any)
                || cost(&usual).is_finite() && !is_promising(cost(&any), seen, noise) =>
        {
            Ok(usual)
        }
        (Err(_), usual) => usual,
        (any, _) => any,
    }
}

/// Runs the whole search from one kind of lens: each camera alone, then all cameras together
/// with corrections of the order of the joints and of the links of the points.
fn solve_from(
    start: Start,
    [seen, single]: [&Observations; 2],
    structure: &Structure,
    noise: f64,
    geared: bool,
) -> Result<Fit, FitError> {
    let hold = |options: Options<'static>| match start {
        Start::AnyLens => options,
        Start::UsualLens => Options {
            free: Free::EverythingButLenses,
            ..options
        },
    };
    let cameras: Vec<usize> = (0..seen.picture_sizes.len()).collect();
    let alone = |camera: &usize| -> Result<Fit, FitError> {
        let fit = fit_camera([seen, single], structure, noise, *camera, (geared, start))?;
        // A mirror image (near and far swapped) cannot be joined to a right answer, so each
        // camera first decides between the two.
        Ok(match cameras.len() {
            1 => fit,
            _ => settle_mirrors(
                fit,
                &only_camera(seen, *camera),
                &hold(rough_options(noise)),
                &hold(fine_options(noise)),
            ),
        })
    };
    let mut answers = side_by_side(&cameras, alone).into_iter();
    let mut best = answers.next().ok_or(FitError::NoAnswer)??;
    for (camera, other) in answers.enumerate() {
        // A camera that sees too little cannot help, but the others still can.
        if let Ok(other) = other {
            best = join(best, other, seen, camera + 1);
        }
    }
    place_missing_points(&mut best, seen);
    for _ in 0..3 {
        improve_order(&mut best, seen, single, noise);
        best = solve(best, seen, &options(noise, 25, 1.0, Free::Everything));
        if reassign(&mut best, seen, noise) == 0 {
            break;
        }
    }
    give_up_on_unseen_joints(&mut best);
    best = solve(best, seen, &fine_options(noise));
    let mut best = take_back_points(best, seen, single, noise);
    // A dropped point is on the link that missed it the least, which means nothing. The link
    // from its own movement, which `structure` has, is a better guess.
    let links = structure.link_of_track.iter().zip(&best.points);
    let links = links
        .zip(&best.structure.link_of_track)
        .map(|((shown, point), last)| if point.is_none() { *shown } else { *last });
    best.structure.link_of_track = links.collect();
    Ok(best)
}

/// Gives dropped points and joints another chance, and keeps the result while it lowers the
/// error. In a rough fit a whole link can look wrong, and its joint is then given up with it.
fn take_back_points(mut fit: Fit, seen: &Observations, single: &Observations, noise: f64) -> Fit {
    const ROUNDS: usize = 3;
    let fine = fine_options(noise);
    for _ in 0..ROUNDS {
        let mut trial = fit.clone();
        place_missing_points(&mut trial, seen);
        add_left_out_joints(&mut trial, seen, single, noise);
        improve_order(&mut trial, seen, single, noise);
        trial = solve(trial, seen, &options(noise, 25, 1.0, Free::Everything));
        reassign(&mut trial, seen, noise);
        give_up_on_unseen_joints(&mut trial);
        trial = solve(trial, seen, &fine);
        if fair_cost(&trial, seen, &fine) >= 0.99 * fair_cost(&fit, seen, &fine) {
            break;
        }
        fit = trial;
    }
    fit
}

/// Returns the settings for the last solution, when the answer is nearly right.
pub(crate) fn fine_options(noise: f64) -> Options<'static> {
    Options {
        fades: true,
        ..options(noise, 60, 0.5, Free::Everything)
    }
}

/// Returns the settings for a start that is far from its answer.
pub(crate) fn rough_options(noise: f64) -> Options<'static> {
    options(noise, 40, 2.0, Free::Everything)
}

/// Returns the settings of the solver. `looseness` is large for a rough start: large errors
/// then still pull the answer into place. The error limit is `4 * looseness * noise` pixels.
pub(crate) fn options(
    noise: f64,
    iterations: usize,
    looseness: f64,
    free: Free,
) -> Options<'static> {
    Options {
        iterations,
        enough: 1e-9,
        robust: 4.0 * looseness * noise,
        fades: false,
        lens_prior: 30.0 * noise * noise * looseness,
        gear_prior: 4.0 * noise * noise,
        free,
        facts: None,
    }
}

/// Returns the best answer from the pictures of one camera alone. All guesses of its focal
/// length are calculated at the same time, and `combine` takes the best branches from them.
fn fit_camera(
    [seen, single]: [&Observations; 2],
    structure: &Structure,
    noise: f64,
    camera: usize,
    (geared, start): (bool, Start),
) -> Result<Fit, FitError> {
    let alone = only_camera(seen, camera);
    let single = only_camera(single, camera);
    let (free, guesses) = match start {
        Start::AnyLens => (Free::Everything, &FOCAL_GUESSES[..]),
        Start::UsualLens => (Free::EverythingButLenses, &[USUAL_FOCAL][..]),
    };
    let final_check = options(noise, 25, 1.0, free);
    let from_guess = |guess: f64| -> Result<(f64, Fit), FitError> {
        let mut start = build_up(&single, structure, noise, camera, (guess, geared))?;
        improve_order(&mut start, &alone, &single, noise);
        add_left_out_joints(&mut start, &alone, &single, noise);
        let fit = solve(start, &alone, &final_check);
        Ok((fair_cost(&fit, &alone, &final_check), fit))
    };
    let mut failure = FitError::NothingMoved;
    let mut answers = vec![];
    for answer in side_by_side(guesses, |guess| from_guess(*guess)) {
        match answer {
            Ok(answer) => answers.push(answer),
            Err(error) => failure = error,
        }
    }
    combine(answers, &alone, &final_check).ok_or(failure)
}

/// Gives each joint that is not solved another chance, with the points that really moved with
/// its motor. The first guess of the links can leave such a joint without points. The joint
/// stays only when it lowers the error.
fn add_left_out_joints(fit: &mut Fit, seen: &Observations, single: &Observations, noise: f64) {
    for motor in 0..fit.solved.len() {
        let moved: Vec<usize> = responses_to(single, motor, noise)
            .iter()
            .enumerate()
            .filter(|(track, moved)| **moved == Some(true) && fit.points[*track].is_some())
            .map(|(track, _)| track)
            .collect();
        if fit.solved[motor] || moved.len() < FEWEST_POINTS {
            continue;
        }
        let without = improve_order(fit, seen, single, noise);
        let mut trial = fit.clone();
        trial.solved[motor] = true;
        for &track in &moved {
            trial.structure.link_of_track[track] = Some(motor);
        }
        let alone = single.only_poses(single.poses_of_motor_alone(motor));
        let search = options(noise, 15, 2.0, Free::Screw(motor));
        trial = best_axis(trial, &alone, motor, &moved, &search);
        if improve_order(&mut trial, seen, single, noise) < without {
            *fit = trial;
        }
    }
}

/// Returns the same data with the points of all other cameras hidden. The numbers of the tracks
/// stay the same.
pub(crate) fn only_camera(seen: &Observations, camera: usize) -> Observations {
    let hide = |track: &Track| {
        if track.camera == camera {
            track.clone()
        } else {
            Track::new(track.camera, vec![None; track.pixels.len()])
        }
    };
    Observations {
        tracks: seen.tracks.iter().map(hide).collect(),
        ..seen.clone()
    }
}

/// Returns an answer in which nothing is known but a guess of the focal length, as a multiple
/// of the picture width. The axes are placeholders.
pub(crate) fn blank_fit(
    seen: &Observations,
    structure: &Structure,
    focal_guess: f64,
    geared: bool,
    noise: f64,
) -> Fit {
    let lenses = seen.picture_sizes.iter().map(|size| Lens {
        focal: focal_guess * size[0],
        center: [size[0] / 2.0, size[1] / 2.0],
        radial: [0.0, 0.0],
    });
    let nowhere = |kind: &JointKind| Screw {
        kind: *kind,
        direction: Vector3::z_axis(),
        through: Point3::new(0.0, 0.0, 1.0),
    };
    Fit {
        structure: structure.clone(),
        lenses: lenses.collect(),
        to_camera: vec![Isometry3::identity(); seen.picture_sizes.len()],
        screws: structure.kinds.iter().map(nowhere).collect(),
        pins: vec![],
        parallel: vec![],
        ratios: vec![1.0; structure.parent.len()],
        geared: vec![geared; structure.parent.len()],
        solved: vec![true; structure.parent.len()],
        unclear_kind: vec![false; structure.parent.len()],
        rivals: vec![None; structure.parent.len()],
        points: vec![None; seen.tracks.len()],
        disagreement: vec![f64::INFINITY; structure.parent.len()],
        too_small: vec![false; structure.parent.len()],
        loose: vec![false; structure.parent.len()],
        unexplained_pair: vec![false; structure.parent.len()],
        is_strained: false,
        has_unknown_part: false,
        has_short_turn: false,
        shared_tilt: None,
        others: vec![],
        pixel_error: f64::INFINITY,
        noise,
        covariance: None,
        unproven: vec![],
    }
}

/// Builds an answer for one camera, one joint at a time and base first, from the poses in which
/// each motor moves alone. An error means that nothing moved, or that the points ended in no
/// sensible place.
fn build_up(
    seen: &Observations,
    structure: &Structure,
    noise: f64,
    camera: usize,
    (focal_guess, geared): (f64, bool),
) -> Result<Fit, FitError> {
    let mut fit = blank_fit(seen, structure, focal_guess, geared, noise);
    let mut order: Vec<usize> = (0..structure.parent.len()).collect();
    order.sort_by_key(|&motor| (structure.chain(motor).len(), motor));
    // A joint that is not solved yet stands still in the poses used so far, so points beyond it
    // can already be used. For that reason joints are marked as unsolved only at the end.
    let mut solved = vec![false; structure.parent.len()];
    let mut used_poses = vec![];
    for motor in order {
        let carrier = structure.parent[motor];
        let moved = tracks_moved_by(structure, seen, motor);
        if moved.len() < FEWEST_POINTS || carrier.is_some_and(|carrier| !solved[carrier]) {
            continue;
        }
        solved[motor] = true;
        let known = moved.iter().filter(|&&t| fit.points[t].is_some()).count();
        let free = if known >= FEWEST_POINTS {
            Free::Screw(motor)
        } else {
            place_on_rays(&mut fit, seen, &moved, camera);
            Free::EverythingButLenses
        };
        let poses = seen.poses_of_motor_alone(motor);
        let alone = seen.only_poses(poses.iter().copied());
        fit = best_axis(fit, &alone, motor, &moved, &options(noise, 15, 2.0, free));
        used_poses.extend(poses);
        let so_far = seen.only_poses(used_poses.iter().copied());
        // The first few joints hardly show the lens. A free lens would then take a very wrong
        // value and spoil the machine with it.
        let held = Free::EverythingButLenses;
        fit = solve(fit, &so_far, &options(noise, 12, 1.5, held));
        let depth = mean_depth(&fit);
        if !(depth.is_finite() && depth > 0.0) {
            return Err(FitError::NoAnswer);
        }
        fit.rescale(1.0 / depth);
    }
    fit.solved = solved;
    if !fit.solved.contains(&true) {
        return Err(FitError::NothingMoved);
    }
    place_missing_points(&mut fit, seen);
    Ok(fit)
}

/// Returns the tracks whose link the joint moves, itself or through joints that it carries, and
/// that were seen in the reference pose.
fn tracks_moved_by(structure: &Structure, seen: &Observations, motor: usize) -> Vec<usize> {
    (0..seen.tracks.len())
        .filter(|&track| seen.tracks[track].pixels[0].is_some())
        .filter(|&track| {
            structure.link_of_track[track]
                .is_some_and(|link| structure.chain(link).contains(&motor))
        })
        .collect()
}

/// Returns the place at `depth` on the line of sight of a pixel, in the frame of the camera.
/// The distortion of the lens is ignored, because the result is only a start.
pub(crate) fn on_ray(lens: &Lens, pixel: [f64; 2], depth: f64) -> Point3<f64> {
    Point3::new(
        depth * (pixel[0] - lens.center[0]) / lens.focal,
        depth * (pixel[1] - lens.center[1]) / lens.focal,
        depth,
    )
}

/// Gives each point that is on a link but has no place a start: on its line of sight, at the
/// mean depth of the other points.
pub(crate) fn place_missing_points(fit: &mut Fit, seen: &Observations) {
    let depth = mean_depth(fit);
    for (index, track) in seen.tracks.iter().enumerate() {
        let on_a_link = fit.structure.link_of_track[index].is_some();
        if let (None, true, Some(pixel)) = (fit.points[index], on_a_link, track.pixels[0]) {
            let place = fit.to_camera[track.camera];
            let near = place * Point3::new(0.0, 0.0, depth);
            let point = on_ray(&fit.lenses[track.camera], pixel, near.z.max(0.1 * depth));
            fit.points[index] = Some(place.inverse() * point);
        }
    }
}

/// Marks joints that move too few points as unsolved.
fn give_up_on_unseen_joints(fit: &mut Fit) {
    for motor in 0..fit.solved.len() {
        let carried = (0..fit.points.len()).filter(|&track| {
            fit.uses(track)
                && fit.structure.link_of_track[track]
                    .is_some_and(|link| fit.structure.chain(link).contains(&motor))
        });
        if carried.count() < FEWEST_POINTS {
            fit.solved[motor] = false;
        }
    }
}

/// Returns the mean distance of the used points from the first camera, along its line of view.
/// Not a number when no point is used.
pub(crate) fn mean_depth(fit: &Fit) -> f64 {
    let used = (0..fit.points.len()).filter(|&track| fit.uses(track));
    let depths: Vec<f64> = used.filter_map(|t| Some(fit.points[t]?.z)).collect();
    depths.iter().sum::<f64>() / depths.len() as f64
}
