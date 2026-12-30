//! Finds the axis of one joint when nothing is known about where it is.
//!
//! What goes in: a fit in which the axes before this joint are known, and the points that the
//! joint moves. What comes out: the fit with the axis of the joint. The solver finds only the
//! nearest low error, so it starts from many directions and the best result counts.

use crate::{
    Fit, Observations, Screw,
    init::on_ray,
    solver::{Options, solve, total_cost},
};
use mechanism::JointKind;
use nalgebra::{Point3, Unit, Vector3};

/// Tries 26 directions in all parts of space, briefly and with at most 16 of the points. Then
/// it goes on from the best four with all points, and returns the answer with the lowest error.
/// `moved` holds the points that the joint moves. The kind of the joint (turn or slide) does
/// not change.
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

/// Returns how far a sliding joint goes for each unit of motor movement: the middle of what
/// each point shows. It assumes that the part moves at right angles to the line of sight.
/// `None` when no point moved.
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

/// Returns the data with at most `count` of the given tracks, evenly spread over the list. All
/// other tracks are hidden.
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

/// Puts each point at depth 1 on its line of sight in the reference pose, as `camera` sees it.
/// The points are in the frame of the machine, so the present place of
/// the camera counts. The depth is free at the start, because pictures do not show size.
pub(crate) fn place_on_rays(fit: &mut Fit, seen: &Observations, tracks: &[usize], camera: usize) {
    let from_camera = fit.to_camera[camera].inverse();
    for &track in tracks {
        if let Some(pixel) = seen.tracks[track].pixels[0] {
            fit.points[track] = Some(from_camera * on_ray(&fit.lenses[camera], pixel, 1.0));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Structure, Track, init::blank_fit};
    use mechanism::JointKind;
    use nalgebra::{Isometry3, Vector3};

    #[test]
    fn a_point_starts_on_the_line_of_sight_of_a_camera_that_has_moved() {
        let track = Track::new(1, vec![Some([400.0, 100.0])]);
        let seen = Observations {
            tracks: vec![track],
            picture_sizes: vec![[640.0, 480.0]; 2],
            motors: vec![vec![0.0]],
        };
        let structure = Structure {
            parent: vec![None],
            link_of_track: vec![Some(0)],
            kinds: vec![JointKind::Rotating],
            drives: vec![vec![(0, 1.0)]],
            notes: vec![None],
        };
        let mut fit = blank_fit(&seen, &structure, 1.0, false, 0.4);
        fit.to_camera[1] =
            Isometry3::new(Vector3::new(0.3, -0.2, 0.5), Vector3::new(0.0, 0.4, 0.1));
        place_on_rays(&mut fit, &seen, &[0], 1);
        let as_seen = fit.to_camera[1] * fit.points[0].unwrap();
        let expected = on_ray(&fit.lenses[1], [400.0, 100.0], 1.0);
        assert!((as_seen - expected).norm() < 1e-12);
    }
}
