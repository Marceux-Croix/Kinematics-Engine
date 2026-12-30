//! Brings points back that have fallen behind a camera.
//!
//! A step of the solver can put a point behind the camera, where it has no pixel and no
//! derivative. No small step can then bring it back.

use crate::{
    Fit, Observations,
    init::{mean_depth, on_ray},
    residuals::{Motions, error},
};
use nalgebra::Point3;

/// Puts each point that is behind its camera in some pose back on its line of sight, as far
/// away as the middle of the machine. A point that has no pixel in the reference pose, or no
/// sensible distance, is dropped.
pub(crate) fn bring_to_front(fit: &mut Fit, seen: &Observations) {
    let motions = Motions::new(fit, seen);
    let middle = Point3::new(0.0, 0.0, mean_depth(fit));
    let is_behind = |track: usize| {
        (0..seen.motors.len()).any(|pose| {
            seen.tracks[track].pixels[pose].is_some()
                && error(fit, seen, &motions, track, pose).is_none()
        })
    };
    let behind: Vec<usize> = (0..fit.points.len())
        .filter(|&track| fit.uses(track) && is_behind(track))
        .collect();
    for track in behind {
        let camera = seen.tracks[track].camera;
        let place = fit.to_camera[camera];
        let depth = (place * middle).z;
        let pixel = seen.tracks[track].pixels[0].filter(|_| depth > 0.0);
        let point = pixel.map(|pixel| on_ray(&fit.lenses[camera], pixel, depth));
        fit.points[track] = point.map(|point| place.inverse() * point);
    }
}
