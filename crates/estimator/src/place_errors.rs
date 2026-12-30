//! Calculates how uncertain the places of the points and of the cameras are.
//!
//! What goes in: a finished fit with its covariance, and the observations. What comes out: one
//! standard deviation for each point in the frame of its link, and for each camera in the frame
//! of the base. The errors of the axes and lenses move every place, so each shared unknown is
//! changed a little, and the shift of each place is measured. A point follows such a change to its
//! own best place. The error that a point has of its own comes on top.

use crate::{
    Fit, Observations,
    init::{fine_options, mean_depth},
    result::{Places, places},
    solver::{PointFollows, point_follows},
};
use nalgebra::{DMatrix, Matrix3, Vector3};

/// The change of an unknown with which the shifts are measured.
const SMALL: f64 = 1e-6;

/// Standard deviations of places, in the unit of length of the fit. `None` where the fit gives
/// no answer.
pub(crate) struct PlaceErrors {
    /// For each joint, one entry for each point of its link, in the order of `Places::points`.
    pub points: Vec<Vec<Option<f64>>>,
    /// One entry for each camera.
    pub cameras: Vec<Option<f64>>,
}

/// Returns the errors of all places. `here` holds the places in `fit`. Without a covariance
/// every entry is `None`.
pub(crate) fn place_errors(fit: &Fit, seen: &Observations, here: &Places) -> PlaceErrors {
    let Some(covariance) = &fit.covariance else {
        return PlaceErrors {
            points: here
                .points
                .iter()
                .map(|own| vec![None; own.len()])
                .collect(),
            cameras: vec![None; here.cameras.len()],
        };
    };
    let follows = point_follows(fit, seen, &fine_options(fit.noise));
    // The other possible machines are not needed, and copying them takes time.
    let plain = Fit {
        others: vec![],
        covariance: None,
        ..fit.clone()
    };
    let free: Vec<usize> = (0..covariance.nrows())
        .filter(|&index| covariance[(index, index)] > 0.0)
        .collect();
    let changed: Vec<Places> = free
        .iter()
        .map(|&index| places(&changed_a_little(&plain, &follows, index)))
        .collect();
    let spread = |slopes: Vec<Vector3<f64>>| variance(&slopes, &free, covariance);
    let points = here.points.iter().enumerate().map(|(joint, own)| {
        let own = own.iter().map(|(track, place)| {
            let moved = changed.iter().map(|places| {
                let there = places.points[joint]
                    .iter()
                    .find(|(other, _)| other == track);
                there.map_or(Vector3::zeros(), |(_, there)| (there - place) / SMALL)
            });
            let alone = follows[*track].as_ref()?.own.trace();
            let random = (spread(moved.collect()) + alone).max(0.0).sqrt();
            // Errors that are not random turn the whole link with its axis.
            let turned = fit.direction_apart(joint) * place.coords.norm();
            Some(random.max(turned)).filter(|error| error.is_finite())
        });
        own.collect()
    });
    let base = (0..fit.screws.len()).find(|&joint| fit.structure.parent[joint].is_none());
    let cameras = here.cameras.iter().enumerate().map(|(camera, pose)| {
        let place = pose.translation.vector;
        let moved = changed
            .iter()
            .map(|places| (places.cameras[camera].translation.vector - place) / SMALL);
        let random = spread(moved.collect()).max(0.0).sqrt();
        let turned = fit.direction_apart(base?) * place.norm();
        Some(random.max(turned)).filter(|error| error.is_finite())
    });
    PlaceErrors {
        points: points.collect(),
        cameras: cameras.collect(),
    }
}

/// Returns the fit with one shared unknown changed by `SMALL`, and every point at its best place
/// after that.
fn changed_a_little(fit: &Fit, follows: &[Option<PointFollows>], index: usize) -> Fit {
    let mut shared = vec![0.0; fit.shared_size()];
    shared[index] = SMALL;
    let points: Vec<_> = follows
        .iter()
        .map(|follows| Some(follows.as_ref()?.slope(index) * SMALL))
        .collect();
    let mut changed = fit.apply(&shared, &points);
    // Pictures do not show the size, so the fit has a unit of its own: the mean distance of the
    // points from the first camera. The changed fit must have the same unit.
    changed.rescale(mean_depth(fit) / mean_depth(&changed));
    changed
}

/// Returns the variance of a place, summed over its three directions. `slopes` says how far the
/// place shifts for each of the unknowns in `free`.
fn variance(slopes: &[Vector3<f64>], free: &[usize], covariance: &DMatrix<f64>) -> f64 {
    let mut sum = Matrix3::zeros();
    for (a, first) in free.iter().zip(slopes) {
        let row = free.iter().zip(slopes);
        let pulled = row.fold(Vector3::zeros(), |sum, (b, second)| {
            sum + second * covariance[(*a, *b)]
        });
        sum += first * pulled.transpose();
    }
    sum.trace()
}
