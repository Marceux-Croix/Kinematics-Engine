//! Joins the answers of several cameras, and chooses which one leads.

use crate::{Fit, Observations, Screw, align::same_frame};
use nalgebra::{Isometry3, Point3, Unit};

/// The camera that saw the most. The answer starts from it.
pub(crate) fn fullest(seen: &Observations) -> usize {
    let mut sightings = vec![0; seen.picture_sizes.len()];
    for track in &seen.tracks {
        sightings[track.camera] += track.pixels.iter().flatten().count();
    }
    // The first of equal cameras.
    (0..sightings.len())
        .rev()
        .max_by_key(|&camera| sightings[camera])
        .unwrap_or(0)
}

/// The same data with camera `other` in the first place and the first in its place.
pub(crate) fn with_first(seen: &Observations, other: usize) -> Observations {
    let mut seen = seen.clone();
    seen.picture_sizes.swap(0, other);
    for track in &mut seen.tracks {
        track.camera = swapped(track.camera, other);
    }
    seen
}

/// The number of a camera in the data of `with_first`.
pub(crate) fn swapped(camera: usize, other: usize) -> usize {
    match camera {
        0 => other,
        camera if camera == other => 0,
        camera => camera,
    }
}

/// Undoes `with_first` on an answer, and expresses it in the frame of the camera
/// that is first again.
pub(crate) fn put_back(mut fit: Fit, other: usize) -> Fit {
    fit.lenses.swap(0, other);
    fit.to_camera.swap(0, other);
    let place = fit.to_camera[0];
    for to_camera in &mut fit.to_camera {
        *to_camera *= place.inverse();
    }
    for screw in &mut fit.screws {
        *screw = moved(screw, &place);
    }
    for pin in &mut fit.pins {
        pin.axis = moved(&pin.axis, &place);
    }
    for point in fit.points.iter_mut().flatten() {
        *point = place * *point;
    }
    let others = std::mem::take(&mut fit.others).into_iter();
    fit.others = others.map(|one| put_back(one, other)).collect();
    fit
}

/// Adds the answer of another camera to the first. A joint that only the other
/// camera saw comes from there.
pub(crate) fn join(mut first: Fit, mut other: Fit, seen: &Observations, camera: usize) -> Fit {
    const FEWEST_SHARED: usize = 2;
    let both: Vec<usize> = (0..first.solved.len())
        .filter(|&motor| first.solved[motor] && other.solved[motor])
        .collect();
    if both.len() < FEWEST_SHARED {
        return first;
    }
    let shared = |fit: &Fit| -> Vec<(Screw, f64)> {
        let joint = |&m: &usize| (fit.screws[m], fit.ratios[m]);
        both.iter().map(joint).collect()
    };
    let (scale, place) = same_frame(&shared(&other), &shared(&first));
    other.rescale(scale);
    first.lenses[camera] = other.lenses[camera];
    // The solution for the other camera alone may have moved that camera with the machine.
    first.to_camera[camera] = other.to_camera[camera] * place.inverse();
    for motor in 0..first.solved.len() {
        if other.solved[motor] && !first.solved[motor] {
            first.solved[motor] = true;
            first.screws[motor] = moved(&other.screws[motor], &place);
            first.ratios[motor] = other.ratios[motor];
            first.structure.parent[motor] = other.structure.parent[motor];
        }
    }
    for index in (0..seen.tracks.len()).filter(|&index| seen.tracks[index].camera == camera) {
        first.structure.link_of_track[index] = other.structure.link_of_track[index];
        let theirs: Option<Point3<f64>> = other.points[index];
        first.points[index] = theirs.map(|point| place * point);
    }
    first
}

fn moved(screw: &Screw, place: &Isometry3<f64>) -> Screw {
    Screw {
        direction: Unit::new_normalize(place * screw.direction.into_inner()),
        through: place * screw.through,
        kind: screw.kind,
    }
}
