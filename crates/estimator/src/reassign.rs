//! Moves points to the link that explains them, and drops points that no link explains.
//!
//! The first guess of the link of a point comes from which motors move it, and a point near an
//! axis hardly moves. With a calculated machine, the pixel errors tell better on which link a
//! point is.

use crate::{
    Fit, Observations, Structure,
    residuals::{Motions, error, row},
    solver::track_cost,
};
use nalgebra::{Matrix3, Point3, Vector3};

/// A track is dropped when its usual error is more than this many times the middle one of all
/// tracks (or the noise, when that is larger).
const BAD_TRACK: f64 = 3.0;

/// Moves each point to the neighboring link that explains it clearly better than its own, and
/// drops points that no link explains. Returns how many points changed.
pub(crate) fn reassign(fit: &mut Fit, seen: &Observations, noise: f64) -> usize {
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
    // While the whole fit is still rough, its middle error is large too. So good points are not
    // dropped because the fit is bad.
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

/// Puts each of the tracks on the one of `links` that explains it best, also those that were
/// dropped before. `start` gives a first place for a point without one. A point that no link
/// explains loses its place.
pub(crate) fn place_again(
    fit: &mut Fit,
    seen: &Observations,
    tracks: &[usize],
    links: &[usize],
    start: impl Fn(&Fit, usize) -> Option<Point3<f64>>,
    noise: f64,
) {
    let limit = 4.0 * noise;
    let motions = Motions::new(fit, seen);
    let mut trial = Fit {
        covariance: None,
        ..fit.clone()
    };
    for &track in tracks {
        let mut best: Option<(f64, usize, Point3<f64>)> = None;
        let first = fit.points[track].or_else(|| start(fit, track));
        for &link in links {
            trial.structure.link_of_track[track] = Some(link);
            trial.points[track] = first;
            refine_point(&mut trial, seen, &motions, track, noise);
            let cost = track_cost(&trial, seen, &motions, track, limit);
            let follows = usual_error(&trial, seen, &motions, track) < BAD_TRACK * noise;
            if let (true, Some(point)) = (follows, trial.points[track])
                && best.is_none_or(|(lowest, ..)| cost < lowest)
            {
                best = Some((cost, link, point));
            }
        }
        fit.points[track] = best.map(|(.., point)| point);
        if let Some((_, link, _)) = best {
            fit.structure.link_of_track[track] = Some(link);
        }
    }
}

/// Returns the middle pixel error of a track, infinite when it was never seen. An average would
/// not do: the tracker can take a whole link for something else in one picture, and all its
/// points would then look bad.
pub(crate) fn usual_error(fit: &Fit, seen: &Observations, motions: &Motions, track: usize) -> f64 {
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

/// Returns the link that carries this one and the links that it carries.
fn neighbors(structure: &Structure, link: usize) -> impl Iterator<Item = usize> {
    let carrier = structure.parent[link];
    (0..structure.parent.len())
        .filter(move |&other| Some(other) == carrier || structure.parent[other] == Some(link))
}

/// Finds the best place of one point while everything else stands still.
fn refine_point(fit: &mut Fit, seen: &Observations, motions: &Motions, track: usize, noise: f64) {
    for _ in 0..10 {
        let (mut square, mut pull) = (Matrix3::zeros(), Vector3::zeros());
        for row in (0..seen.motors.len())
            .filter_map(|pose| row(fit, seen, motions, track, pose, &mut vec![]))
        {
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
