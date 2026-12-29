//! Finds one joint axis with no idea of where it is, from many directions.

use crate::{
    Fit, Observations, Screw,
    init::on_ray,
    solver::{Options, solve, total_cost},
};
use mechanism::JointKind;
use nalgebra::{Point3, Unit, Vector3};

/// Solves briefly from each of 26 evenly spread directions with some of the
/// points, then goes on with the few best and all points. The kind of the joint stays.
pub(crate) fn best_axis(
    mut fit: Fit,
    seen: &Observations,
    motor: usize,
    moved: &[usize],
    options: &Options,
) -> Fit {
    let places: Vec<Point3<f64>> = moved.iter().filter_map(|&t| fit.points[t]).collect();
    let middle = places.iter().map(|p| p.coords).sum::<Vector3<f64>>() / places.len() as f64;
    let kind = fit.screws[motor].kind;
    if kind == JointKind::Sliding {
        fit.ratios[motor] = usual_slide(&fit, seen, motor, moved).unwrap_or(1.0);
    }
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
                kind,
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

/// How far a sliding joint goes for each unit of motor movement, when it moves across the
/// line of sight: the middle of what the points say.
fn usual_slide(fit: &Fit, seen: &Observations, motor: usize, moved: &[usize]) -> Option<f64> {
    let mut rates: Vec<f64> = vec![];
    for &track in moved {
        let (Some(point), Some(from)) = (fit.points[track], seen.tracks[track].pixels[0]) else {
            continue;
        };
        let camera = seen.tracks[track].camera;
        let near = (fit.to_camera[camera] * point).z / fit.lenses[camera].focal;
        rates.extend((1..seen.motors.len()).filter_map(|pose| {
            let to = seen.tracks[track].pixels[pose]?;
            let shift = (to[0] - from[0]).hypot(to[1] - from[1]);
            Some(shift * near / seen.moved(pose, motor).abs())
        }));
    }
    rates.retain(|rate| rate.is_finite() && *rate > 0.0);
    rates.sort_by(f64::total_cmp);
    rates.get(rates.len() / 2).copied()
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
pub(crate) fn place_on_rays(fit: &mut Fit, seen: &Observations, tracks: &[usize], camera: usize) {
    for &track in tracks {
        if let Some(pixel) = seen.tracks[track].pixels[0] {
            fit.points[track] = Some(on_ray(&fit.lenses[camera], pixel, 1.0));
        }
    }
}
