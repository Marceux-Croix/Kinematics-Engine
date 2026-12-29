//! Finds an answer with no camera data for joints whose kinds are given.
//!
//! A fit of this kind can settle on a wrong answer from a poor start. The joint
//! that moves the most points is solved first, from many axis directions. Its
//! points then have a place in space, and each further joint is found from them.
//! The whole procedure runs once for each guess of the focal length, and the
//! answer that explains the pictures best is kept.

use crate::{
    Fit, FitError, Observations, Screw, Structure, Track,
    axis_start::{best_axis, place_on_rays},
    best_branches::combine,
    cameras::join,
    mirror::settle_mirrors,
    order::improve_order,
    parallel::side_by_side,
    reassign::reassign,
    solver::{Free, Options, fair_cost, solve},
    structure::responses_to,
};
use mechanism::{JointKind, Lens};
use nalgebra::{Isometry3, Point3, Vector3};

/// Focal lengths to try, as multiples of the picture width. They span views from
/// about 100 degrees wide to about 28 degrees.
const FOCAL_GUESSES: [f64; 4] = [0.42, 0.75, 1.2, 2.0];
/// Focal length of a usual webcam, as a multiple of the picture width.
const USUAL_FOCAL: f64 = 0.95;
/// No axis can be found from fewer points.
pub(crate) const FEWEST_POINTS: usize = 4;

/// Which lens each camera starts from.
#[derive(Clone, Copy, PartialEq)]
enum Start {
    /// The best one of several guesses.
    AnyLens,
    /// A usual one, which stays until the cameras are joined.
    UsualLens,
}

/// The whole search, with every joint driven directly or every joint geared. `single` has
/// poses in which each motor moves alone.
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
    // One camera alone hardly shows its lens on small parts. A wrong one then spoils the place
    // of the cameras, and no small step brings it back.
    let cost = |fit: &Fit| fair_cost(fit, seen, &fine_options(noise));
    match (answer, from(Start::UsualLens)) {
        (Ok(any), Ok(usual)) if cost(&usual) < cost(&any) => Ok(usual),
        (Err(_), usual) => usual,
        (any, _) => any,
    }
}

fn solve_from(
    start: Start,
    [seen, single]: [&Observations; 2],
    structure: &Structure,
    noise: f64,
    geared: bool,
) -> Result<Fit, FitError> {
    let hold = |options: Options| match start {
        Start::AnyLens => options,
        Start::UsualLens => Options {
            free: Free::EverythingButLenses,
            ..options
        },
    };
    let cameras: Vec<usize> = (0..seen.picture_sizes.len()).collect();
    let alone = |camera: &usize| -> Result<Fit, FitError> {
        let fit = fit_camera([seen, single], structure, noise, *camera, (geared, start))?;
        // A mirrored answer cannot be joined to a right one.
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
    // A dropped point went to the link that missed it the least, which says nothing. What its
    // own movement showed is a better guess.
    let links = structure.link_of_track.iter().zip(&best.points);
    let links = links
        .zip(&best.structure.link_of_track)
        .map(|((shown, point), last)| if point.is_none() { *shown } else { *last });
    best.structure.link_of_track = links.collect();
    Ok(best)
}

/// Gives points that were dropped another chance. While the fit is still rough, a
/// whole link can look wrong, and its joint is then given up with it.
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

/// Settings for the last solution, when the answer is nearly right.
pub(crate) fn fine_options(noise: f64) -> Options {
    Options {
        fades: true,
        ..options(noise, 60, 0.5, Free::Everything)
    }
}

/// Settings for a start that is far from its answer.
pub(crate) fn rough_options(noise: f64) -> Options {
    options(noise, 40, 2.0, Free::Everything)
}

pub(crate) fn options(noise: f64, iterations: usize, looseness: f64, free: Free) -> Options {
    Options {
        iterations,
        enough: 1e-9,
        robust: 4.0 * looseness * noise,
        fades: false,
        lens_prior: 30.0 * noise * noise * looseness,
        gear_prior: 4.0 * noise * noise,
        free,
    }
}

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

/// Gives each unsolved joint another chance, with the points that really moved
/// with it. The first guess of the links can leave such a joint with no points.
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

fn only_camera(seen: &Observations, camera: usize) -> Observations {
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

/// An answer in which nothing is known yet but a guess of the lens.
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
        is_strained: false,
        has_unknown_part: false,
        has_short_turn: false,
        others: vec![],
        pixel_error: f64::INFINITY,
        noise,
        covariance: None,
    }
}

/// Adds one joint at a time, base first, from poses in which each motor moves alone.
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
    // A joint that is not solved yet does not move in the poses used so far, so
    // points beyond it still count. Joints are marked as unsolved only at the end.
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
        // The first few joints hardly show the lens. A free one then runs away, and takes the
        // machine with it.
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

fn tracks_moved_by(structure: &Structure, seen: &Observations, motor: usize) -> Vec<usize> {
    (0..seen.tracks.len())
        .filter(|&track| seen.tracks[track].pixels[0].is_some())
        .filter(|&track| {
            structure.link_of_track[track]
                .is_some_and(|link| structure.chain(link).contains(&motor))
        })
        .collect()
}

pub(crate) fn on_ray(lens: &Lens, pixel: [f64; 2], depth: f64) -> Point3<f64> {
    Point3::new(
        depth * (pixel[0] - lens.center[0]) / lens.focal,
        depth * (pixel[1] - lens.center[1]) / lens.focal,
        depth,
    )
}

/// Starts points that earlier steps skipped at the depth of their neighbors.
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

/// Marks joints that carry too few points as unsolved.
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

pub(crate) fn mean_depth(fit: &Fit) -> f64 {
    let used = (0..fit.points.len()).filter(|&track| fit.uses(track));
    let depths: Vec<f64> = used.filter_map(|t| Some(fit.points[t]?.z)).collect();
    depths.iter().sum::<f64>() / depths.len() as f64
}
