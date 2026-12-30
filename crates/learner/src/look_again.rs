//! After learning, notices that a camera was bumped and finds its new place. The
//! learned arm stays as it is.

use crate::{look::LearnError, routine::BUMPED, usual_error_at};
use estimator::{Sighting, relocate};
use mechanism::{CameraModel, Mechanism, link_poses};
use vision::{Gray, Steady};

/// Whether a picture shows that the camera no longer stands where it did.
pub fn is_bumped(steady: &Steady, now: &Gray) -> bool {
    steady.shift(now).is_some_and(|shift| shift > BUMPED)
}

/// The same while the arm rests at any pose. `rest` was made when it came to rest, and
/// `first` when the camera's place was learned.
pub fn is_bumped_at_rest(first: &Steady, rest: &Steady, now: &Gray) -> bool {
    let far = |shift: f64| shift > BUMPED;
    is_bumped(rest, now) || first.shift_behind(now).is_some_and(far)
}

/// The new place of a camera. The arm must be at the same pose in both pictures,
/// with the given joint positions.
pub fn find_camera(
    model: &Mechanism,
    camera: &CameraModel,
    joints: &[f64],
    steady: &Steady,
    now: &Gray,
) -> Result<CameraModel, LearnError> {
    let poses = link_poses(model, joints).map_err(|_| LearnError::CameraLost)?;
    let points: Vec<_> = model
        .links
        .iter()
        .zip(&poses)
        .flat_map(|(link, pose)| link.points.iter().map(move |point| pose * point.value))
        .filter_map(|point| {
            let pixel = camera.project(&point)?;
            Some((point, [pixel.x, pixel.y]))
        })
        .collect();
    let places: Vec<[f64; 2]> = points.iter().map(|(_, pixel)| *pixel).collect();
    let sightings: Vec<Sighting> = steady
        .find(now, &places)
        .into_iter()
        .zip(&points)
        .filter_map(|(found, (point, _))| Some((*point, found?)))
        .collect();
    let noise = usual_error_at(now.width as u32);
    relocate(camera, &sightings, noise).ok_or(LearnError::CameraLost)
}
