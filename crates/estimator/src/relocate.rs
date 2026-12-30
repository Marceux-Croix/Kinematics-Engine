//! Finds the new place of a camera that was moved, without learning the machine again.
//!
//! What goes in: the old camera, and points of the machine whose places are known, with the
//! pixels where the camera sees them now. What comes out: the camera with its new place. The
//! lens stays as it was. The method is damped least squares on the six numbers of the place
//! (three for the turn, three for the shift).

use crate::residuals::pixel_by_position;
use mechanism::{CameraModel, Learned};
use nalgebra::{
    Isometry3, Matrix6, Point3, Translation3, UnitQuaternion, Vector2, Vector3, Vector6,
};

/// A point in the root frame and the pixel where it is seen now.
pub type Sighting = (Point3<f64>, [f64; 2]);

/// Fewer sightings than this do not show the place reliably.
const FEWEST: usize = 10;
/// Errors above this pull with constant force, as a multiple of the usual error of a place. One
/// value for each round: the first round is loose, because a bump can shift the picture by a
/// hundred pixels.
const ROUNDS: [f64; 3] = [500.0, 50.0, 5.0];
/// A median error above this multiple of the usual one means that the points do not fit
/// together.
const TOO_FAR: f64 = 5.0;

/// Returns the camera at its new place, or `None` when the sightings do not show it: there are
/// fewer than ten, or they do not fit together. `noise` is the usual error of a place in pixels. The deviation in the result is the usual error
/// of the position, in the unit of length of the model.
pub fn relocate(camera: &CameraModel, sightings: &[Sighting], noise: f64) -> Option<CameraModel> {
    if sightings.len() < FEWEST {
        return None;
    }
    let mut to_camera = camera.pose.value.inverse();
    let mut square = Matrix6::zeros();
    for robust in ROUNDS.map(|times| times * noise) {
        let mut damping = 1e-3;
        for _ in 0..40 {
            let before = cost(camera, &to_camera, sightings, robust);
            let (matrix, pull) = normal(camera, &to_camera, sightings, robust);
            square = matrix;
            let damped = matrix + Matrix6::from_diagonal(&matrix.diagonal()) * damping;
            let step = damped.cholesky()?.solve(&-pull);
            let next = nudge(&to_camera, &step);
            if cost(camera, &next, sightings, robust) < before {
                to_camera = next;
                damping = (damping * 0.2_f64).max(1e-12);
                if step.norm() < 1e-10 {
                    break;
                }
            } else {
                damping *= 8.0;
                if damping > 1e9 {
                    break;
                }
            }
        }
    }
    let mut errors: Vec<f64> = sightings
        .iter()
        .map(|sighting| error(camera, &to_camera, sighting).map_or(f64::INFINITY, |e| e.norm()))
        .collect();
    errors.sort_by(f64::total_cmp);
    let usual = errors[errors.len() / 2];
    if usual > TOO_FAR * noise {
        return None;
    }
    let spread = square.try_inverse()? * (usual / 1.177).powi(2);
    let deviation = (spread[(3, 3)] + spread[(4, 4)] + spread[(5, 5)]).sqrt();
    Some(CameraModel {
        pose: Learned::estimated(to_camera.inverse(), deviation),
        ..camera.clone()
    })
}

/// Returns the place after a small step: three numbers for the turn (radians) and three for the
/// shift.
fn nudge(place: &Isometry3<f64>, step: &Vector6<f64>) -> Isometry3<f64> {
    let turn = UnitQuaternion::from_scaled_axis(step.fixed_rows::<3>(0).into_owned());
    Translation3::from(step.fixed_rows::<3>(3).into_owned()) * turn * place
}

/// Returns predicted minus seen pixel, or `None` when the point is behind the camera.
fn error(
    camera: &CameraModel,
    to_camera: &Isometry3<f64>,
    (point, pixel): &Sighting,
) -> Option<Vector2<f64>> {
    let predicted = camera.lens.value.project(&(to_camera * point))?;
    Some(Vector2::new(predicted.x - pixel[0], predicted.y - pixel[1]))
}

/// Returns the sum of all errors. An error counts as its square up to `robust` pixels, and in
/// proportion above.
fn cost(camera: &CameraModel, place: &Isometry3<f64>, all: &[Sighting], robust: f64) -> f64 {
    let one = |sighting| {
        let size = error(camera, place, sighting).map_or(1e4, |error| error.norm());
        if size <= robust {
            size * size
        } else {
            robust * (2.0 * size - robust)
        }
    };
    all.iter().map(one).sum()
}

/// Returns the linear system for the next step: the products of the derivatives with each
/// other, and with the errors.
fn normal(
    camera: &CameraModel,
    place: &Isometry3<f64>,
    all: &[Sighting],
    robust: f64,
) -> (Matrix6<f64>, Vector6<f64>) {
    let (mut square, mut pull) = (Matrix6::identity() * 1e-9, Vector6::zeros());
    for sighting in all {
        let Some(error) = error(camera, place, sighting) else {
            continue;
        };
        let point = place * sighting.0;
        let by_position = pixel_by_position(&camera.lens.value, &point);
        let weight = (robust / error.norm()).min(1.0);
        let effect: [Vector2<f64>; 6] = std::array::from_fn(|index| {
            let unit = Vector3::ith(index % 3, 1.0);
            if index < 3 {
                by_position * unit.cross(&point.coords)
            } else {
                by_position * unit
            }
        });
        for a in 0..6 {
            pull[a] += weight * effect[a].dot(&error);
            for b in 0..6 {
                square[(a, b)] += weight * effect[a].dot(&effect[b]);
            }
        }
    }
    (square, pull)
}
