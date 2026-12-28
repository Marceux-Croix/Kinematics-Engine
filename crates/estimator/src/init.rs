//! Finds a starting answer with no camera data, then solves everything together.
//!
//! A fit of this kind can settle on a wrong answer from a poor start. The motor
//! that moves the most points is solved first, from many axis directions. Its
//! points then have a place in space, and each further joint is found from them.
//! The whole procedure runs once for each guess of the focal length, and the
//! answer that explains the pictures best is kept.

use crate::{
    Fit, Observations, Screw, Structure, Track,
    agreement::disagreement,
    cameras::{fullest, join, put_back, with_first},
    gears::{cost_with_gears, with_gears, without_gears},
    mirror::settle_mirrors,
    order::improve_order,
    residuals::{Motions, error, row},
    solver::{Free, Options, covariance, fair_cost, solve, total_cost, track_cost},
    structure::responses_to,
};
use mechanism::Lens;
use nalgebra::{Isometry3, Matrix3, Point3, Unit, Vector3};
use thiserror::Error;

/// Focal lengths to try, as multiples of the picture width. They span views from
/// about 100 degrees wide to about 28 degrees.
const FOCAL_GUESSES: [f64; 4] = [0.42, 0.75, 1.2, 2.0];
const FEWEST_POINTS: usize = 4;

#[derive(Debug, Error, PartialEq)]
pub enum FitError {
    #[error("no point moved with any motor")]
    NothingMoved,
    #[error("the pictures do not lead to an answer")]
    NoAnswer,
}

/// `noise` is the usual tracking error in pixels.
pub fn fit(seen: &Observations, structure: &Structure, noise: f64) -> Result<Fit, FitError> {
    let leader = fullest(seen);
    if leader == 0 {
        return fit_from_first(seen, structure, noise);
    }
    let led = fit_from_first(&with_first(seen, leader), structure, noise)?;
    let mut fit = put_back(led, leader);
    fit.covariance = Some(covariance(&fit, seen, &fine_options(noise)));
    Ok(fit)
}

/// The answer in the frame of the first camera, starting from what it saw.
fn fit_from_first(seen: &Observations, structure: &Structure, noise: f64) -> Result<Fit, FitError> {
    let fine = fine_options(noise);
    let direct = solve_all(seen, structure, noise, false);
    let released = direct.as_ref().ok().map(|fit| with_gears(fit, seen, &fine));
    let mut best = match (direct, released) {
        (Ok(direct), Some(None)) => direct,
        // Wrong ratios also spoil the start, so the search runs again with gears.
        (direct, released) => {
            let again = solve_all(seen, structure, noise, true).ok();
            let pruned = again.as_ref().and_then(|fit| with_gears(fit, seen, &fine));
            let plain = again.as_ref().map(|fit| without_gears(fit, seen, &fine));
            let all = [direct.ok(), released.flatten(), again, pruned, plain];
            all.into_iter()
                .flatten()
                .map(|fit| (cost_with_gears(&fit, seen, &fine, noise), fit))
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .ok_or(FitError::NoAnswer)?
                .1
        }
    };
    best = settle_mirrors(best, seen, &fine);
    best.disagreement = disagreement(&best, seen, &fine);
    let depth = mean_depth(&best);
    best.rescale(1.0 / depth);
    best.covariance = Some(covariance(&best, seen, &fine));
    Ok(best)
}

/// The whole search, with every joint driven directly or every joint geared.
fn solve_all(
    seen: &Observations,
    structure: &Structure,
    noise: f64,
    geared: bool,
) -> Result<Fit, FitError> {
    let mut best = fit_camera(seen, structure, noise, 0, geared)?;
    for camera in 1..seen.picture_sizes.len() {
        // A camera that sees too little cannot help, but the others still can.
        if let Ok(other) = fit_camera(seen, structure, noise, camera, geared) {
            best = join(best, other, seen, camera);
        }
    }
    place_missing_points(&mut best, seen);
    for _ in 0..3 {
        improve_order(&mut best, seen, noise);
        best = solve(best, seen, &options(noise, 25, 1.0, Free::Everything));
        if reassign(&mut best, seen, noise) == 0 {
            break;
        }
    }
    give_up_on_unseen_joints(&mut best);
    best = solve(best, seen, &fine_options(noise));
    Ok(take_back_points(best, seen, noise))
}

/// Gives points that were dropped another chance. While the fit is still rough, a
/// whole link can look wrong, and its joint is then given up with it.
fn take_back_points(mut fit: Fit, seen: &Observations, noise: f64) -> Fit {
    const ROUNDS: usize = 3;
    let fine = fine_options(noise);
    for _ in 0..ROUNDS {
        let mut trial = fit.clone();
        place_missing_points(&mut trial, seen);
        add_left_out_joints(&mut trial, seen, noise);
        improve_order(&mut trial, seen, noise);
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

/// Solves again with more data, starting from an earlier answer to part of it.
pub fn refine(fit: &Fit, seen: &Observations, noise: f64) -> Fit {
    solve(fit.clone(), seen, &fine_options(noise))
}

fn options(noise: f64, iterations: usize, looseness: f64, free: Free) -> Options {
    Options {
        iterations,
        robust: 4.0 * looseness * noise,
        fades: false,
        lens_prior: 30.0 * noise * noise * looseness,
        gear_prior: 4.0 * noise * noise,
        free,
    }
}

fn fit_camera(
    seen: &Observations,
    structure: &Structure,
    noise: f64,
    camera: usize,
    geared: bool,
) -> Result<Fit, FitError> {
    let alone = only_camera(seen, camera);
    let final_check = options(noise, 25, 1.0, Free::Everything);
    let mut failure = FitError::NothingMoved;
    let mut best: Option<(f64, Fit)> = None;
    for guess in FOCAL_GUESSES {
        match build_up(&alone, structure, noise, camera, (guess, geared)) {
            Ok(mut start) => {
                improve_order(&mut start, &alone, noise);
                add_left_out_joints(&mut start, &alone, noise);
                let fit = solve(start, &alone, &final_check);
                let cost = fair_cost(&fit, &alone, &final_check);
                if best.as_ref().is_none_or(|(lowest, _)| cost < *lowest) {
                    best = Some((cost, fit));
                }
            }
            Err(error) => failure = error,
        }
    }
    best.map(|(_, fit)| fit).ok_or(failure)
}

/// Gives each unsolved joint another chance, with the points that really moved
/// with it. The first guess of the links can leave such a joint with no points.
fn add_left_out_joints(fit: &mut Fit, seen: &Observations, noise: f64) {
    for motor in 0..fit.solved.len() {
        let moved: Vec<usize> = responses_to(seen, motor, noise)
            .iter()
            .enumerate()
            .filter(|(track, moved)| **moved == Some(true) && fit.points[*track].is_some())
            .map(|(track, _)| track)
            .collect();
        if fit.solved[motor] || moved.len() < FEWEST_POINTS {
            continue;
        }
        let without = improve_order(fit, seen, noise);
        let mut trial = fit.clone();
        trial.solved[motor] = true;
        for &track in &moved {
            trial.structure.link_of_track[track] = Some(motor);
        }
        let alone = seen.only_poses(seen.poses_of_motor_alone(motor));
        let search = options(noise, 15, 2.0, Free::Screw(motor));
        trial = best_axis(trial, &alone, motor, &moved, &search);
        if improve_order(&mut trial, seen, noise) < without {
            *fit = trial;
        }
    }
}

fn only_camera(seen: &Observations, camera: usize) -> Observations {
    let hide = |track: &Track| {
        if track.camera == camera {
            track.clone()
        } else {
            Track {
                camera: track.camera,
                pixels: vec![None; track.pixels.len()],
            }
        }
    };
    Observations {
        tracks: seen.tracks.iter().map(hide).collect(),
        ..seen.clone()
    }
}

/// Adds one joint at a time, base first.
fn build_up(
    seen: &Observations,
    structure: &Structure,
    noise: f64,
    camera: usize,
    (focal_guess, geared): (f64, bool),
) -> Result<Fit, FitError> {
    let lenses = seen.picture_sizes.iter().map(|size| Lens {
        focal: focal_guess * size[0],
        center: [size[0] / 2.0, size[1] / 2.0],
        radial: [0.0, 0.0],
    });
    let nowhere = Screw {
        direction: Vector3::z_axis(),
        through: Point3::new(0.0, 0.0, 1.0),
    };
    let mut fit = Fit {
        structure: structure.clone(),
        lenses: lenses.collect(),
        to_camera: vec![Isometry3::identity(); seen.picture_sizes.len()],
        screws: vec![nowhere; structure.parent.len()],
        ratios: vec![1.0; structure.parent.len()],
        geared: vec![geared; structure.parent.len()],
        solved: vec![true; structure.parent.len()],
        rivals: vec![None; structure.parent.len()],
        points: vec![None; seen.tracks.len()],
        disagreement: vec![f64::INFINITY; structure.parent.len()],
        pixel_error: f64::INFINITY,
        noise,
        covariance: None,
    };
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
        fit = solve(fit, &so_far, &options(noise, 12, 1.5, Free::Everything));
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

/// Solves briefly from each of 26 evenly spread directions with some of the
/// points, then goes on with the few best and all points.
fn best_axis(
    fit: Fit,
    seen: &Observations,
    motor: usize,
    moved: &[usize],
    options: &Options,
) -> Fit {
    let places: Vec<Point3<f64>> = moved.iter().filter_map(|&t| fit.points[t]).collect();
    let middle = places.iter().map(|p| p.coords).sum::<Vector3<f64>>() / places.len() as f64;
    let some = some_tracks(seen, moved, 16);
    let quick = Options {
        iterations: 8,
        ..*options
    };
    let mut starts: Vec<(f64, Fit)> = (0..27)
        .map(|index| {
            Vector3::new(index % 3, index / 3 % 3, index / 9).map(|step| step as f64 - 1.0)
        })
        .filter(|direction| direction.norm() > 0.5)
        .map(|direction| {
            let mut start = fit.clone();
            start.screws[motor] = Screw {
                direction: Unit::new_normalize(direction),
                through: middle.into(),
            };
            solve(start, &some, &quick)
        })
        .map(|start| (total_cost(&start, &some, &quick), start))
        .collect();
    starts.sort_by(|a, b| a.0.total_cmp(&b.0));
    starts
        .into_iter()
        .take(4)
        .map(|(_, start)| solve(start, seen, options))
        .map(|solved| (total_cost(&solved, seen, options), solved))
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map_or(fit.clone(), |(_, solved)| solved)
}

/// At most `count` of the tracks, evenly spread. The others are hidden.
fn some_tracks(seen: &Observations, tracks: &[usize], count: usize) -> Observations {
    let every = tracks.len().div_ceil(count).max(1);
    let kept: Vec<usize> = tracks.iter().copied().step_by(every).collect();
    let mut some = seen.clone();
    for (index, track) in some.tracks.iter_mut().enumerate() {
        if !kept.contains(&index) {
            track.pixels.fill(None);
        }
    }
    some
}

/// Puts points at distance one along the line of sight of the reference pose.
fn place_on_rays(fit: &mut Fit, seen: &Observations, tracks: &[usize], camera: usize) {
    for &track in tracks {
        if let Some(pixel) = seen.tracks[track].pixels[0] {
            fit.points[track] = Some(on_ray(&fit.lenses[camera], pixel, 1.0));
        }
    }
}

fn on_ray(lens: &Lens, pixel: [f64; 2], depth: f64) -> Point3<f64> {
    Point3::new(
        depth * (pixel[0] - lens.center[0]) / lens.focal,
        depth * (pixel[1] - lens.center[1]) / lens.focal,
        depth,
    )
}

/// Starts points that earlier steps skipped at the depth of their neighbors.
fn place_missing_points(fit: &mut Fit, seen: &Observations) {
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

/// A track is dropped when its usual error is this many times the middle one.
const BAD_TRACK: f64 = 3.0;

/// Moves each point to the neighboring link that explains it best, and drops
/// points that no link explains. Returns how many points changed.
fn reassign(fit: &mut Fit, seen: &Observations, noise: f64) -> usize {
    let limit = 4.0 * noise;
    let motions = Motions::new(fit, seen);
    let mut changed = 0;
    let mut usual_errors = vec![];
    for track in (0..seen.tracks.len())
        .filter(|&t| fit.uses(t))
        .collect::<Vec<_>>()
    {
        let (Some(link), Some(point)) = (fit.structure.link_of_track[track], fit.points[track])
        else {
            continue;
        };
        let mut trial = Fit {
            covariance: None,
            ..fit.clone()
        };
        let mut best = (track_cost(fit, seen, &motions, track, limit), link, point);
        for other in neighbors(&fit.structure, link).filter(|&m| fit.solved[m]) {
            trial.structure.link_of_track[track] = Some(other);
            trial.points[track] = Some(point);
            refine_point(&mut trial, seen, &motions, track, noise);
            let cost = track_cost(&trial, seen, &motions, track, limit);
            if let (true, Some(moved)) = (cost < 0.98 * best.0, trial.points[track]) {
                best = (cost, other, moved);
            }
        }
        changed += usize::from(best.1 != link);
        fit.structure.link_of_track[track] = Some(best.1);
        fit.points[track] = Some(best.2);
        usual_errors.push((track, usual_error(fit, seen, &motions, track)));
    }
    // While the whole fit is still rough, its middle error is large too, so good
    // points are not dropped for the fault of the fit.
    usual_errors.sort_by(|a, b| a.1.total_cmp(&b.1));
    let middle = usual_errors
        .get(usual_errors.len() / 2)
        .map_or(noise, |(_, e)| *e);
    for (track, _) in usual_errors
        .iter()
        .filter(|(_, e)| *e > BAD_TRACK * middle.max(noise))
    {
        fit.points[*track] = None;
        changed += 1;
    }
    changed
}

/// The middle error of a track. The tracker can take a whole link for something else
/// in one picture, and an average would then condemn all its points.
fn usual_error(fit: &Fit, seen: &Observations, motions: &Motions, track: usize) -> f64 {
    let mut errors: Vec<f64> = (0..seen.motors.len())
        .filter(|&pose| seen.tracks[track].pixels[pose].is_some())
        .map(|pose| error(fit, seen, motions, track, pose).map_or(f64::INFINITY, |e| e.norm()))
        .collect();
    errors.sort_by(f64::total_cmp);
    errors
        .get(errors.len() / 2)
        .copied()
        .unwrap_or(f64::INFINITY)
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

fn neighbors(structure: &Structure, link: usize) -> impl Iterator<Item = usize> {
    let carrier = structure.parent[link];
    (0..structure.parent.len())
        .filter(move |&other| Some(other) == carrier || structure.parent[other] == Some(link))
}

/// Finds the best place of one point while everything else stays still.
fn refine_point(fit: &mut Fit, seen: &Observations, motions: &Motions, track: usize, noise: f64) {
    for _ in 0..10 {
        let (mut square, mut pull) = (Matrix3::zeros(), Vector3::zeros());
        for row in (0..seen.motors.len()).filter_map(|pose| row(fit, seen, motions, track, pose)) {
            let weight = (4.0 * noise / row.error.norm()).min(1.0);
            square += row.point.transpose() * row.point * weight;
            pull += row.point.transpose() * row.error * weight;
        }
        let damped = square + Matrix3::identity() * (1e-6 * square.trace());
        let (Some(inverse), Some(point)) = (damped.try_inverse(), &mut fit.points[track]) else {
            return;
        };
        *point -= inverse * pull;
    }
}

fn mean_depth(fit: &Fit) -> f64 {
    let used = (0..fit.points.len()).filter(|&track| fit.uses(track));
    let depths: Vec<f64> = used.filter_map(|t| Some(fit.points[t]?.z)).collect();
    depths.iter().sum::<f64>() / depths.len() as f64
}
