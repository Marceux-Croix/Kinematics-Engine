//! Joins the answers of several cameras, and chooses which one leads.

use crate::{
    Fit, Observations, Screw,
    align::same_frame,
    join_branches::lay_branches,
    lend_branch::{settle_branches, whole_cost},
    parallel::side_by_side,
};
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
pub(crate) fn join(first: Fit, mut other: Fit, seen: &Observations, camera: usize) -> Fit {
    const FEWEST_SHARED: usize = 2;
    let both: Vec<usize> = (0..first.solved.len())
        .filter(|&motor| first.solved[motor] && other.solved[motor])
        .collect();
    if both.len() < FEWEST_SHARED {
        return first;
    }
    // The solution for the other camera alone may have moved that camera with the machine.
    let own = other.to_camera[camera];
    other = seen_from(other, &own);
    let had_one_camera = camera == 1;
    let laid_by = |by: Option<usize>| -> Option<Fit> {
        let (mut first, mut other) = (first.clone(), other.clone());
        let place = lay_branches(&mut first, &mut other, &both, !had_one_camera, by)?;
        let (ours, theirs) = put_together(first, &other, &both, seen, camera, &place);
        Some(settle_branches(ours, &theirs, seen, camera))
    };
    // Either camera can be wrong about most branches. One that both have right is enough to
    // place the cameras, and then the others show which one it was.
    let bases = both
        .iter()
        .filter(|&&joint| first.structure.parent[joint].is_none());
    let seeds: Vec<Option<usize>> = bases.map(|&base| Some(base)).chain([None]).collect();
    let laid = side_by_side(&seeds, |by| laid_by(*by))
        .into_iter()
        .flatten();
    let best = laid
        .map(|fit| (whole_cost(&fit, seen), fit))
        .min_by(|a, b| a.0.total_cmp(&b.0));
    if let Some((_, fit)) = best {
        return fit;
    }
    let place = lay_whole(&first, &mut other, &both);
    put_together(first, &other, &both, seen, camera, &place).0
}

/// One answer from two that lie on each other after the other one is moved by `place`. The
/// second result has the axes of the other camera where both know them.
fn put_together(
    mut first: Fit,
    other: &Fit,
    both: &[usize],
    seen: &Observations,
    camera: usize,
    place: &Isometry3<f64>,
) -> (Fit, Fit) {
    first.lenses[camera] = other.lenses[camera];
    first.to_camera[camera] = place.inverse();
    for motor in 0..first.solved.len() {
        if other.solved[motor] && !first.solved[motor] {
            first.solved[motor] = true;
            first.screws[motor] = moved(&other.screws[motor], place);
            first.ratios[motor] = other.ratios[motor];
            first.structure.parent[motor] = other.structure.parent[motor];
        }
    }
    for index in (0..seen.tracks.len()).filter(|&index| seen.tracks[index].camera == camera) {
        first.structure.link_of_track[index] = other.structure.link_of_track[index];
        let theirs: Option<Point3<f64>> = other.points[index];
        first.points[index] = theirs.map(|point| place * point);
    }
    let mut theirs = first.clone();
    for &joint in both {
        theirs.screws[joint] = moved(&other.screws[joint], place);
        theirs.ratios[joint] = other.ratios[joint];
    }
    (first, theirs)
}

/// Gives the whole other machine one size, and returns the place that moves it onto the first.
fn lay_whole(first: &Fit, other: &mut Fit, both: &[usize]) -> Isometry3<f64> {
    let shared = |fit: &Fit| -> Vec<(Screw, f64)> {
        let joint = |&joint: &usize| (fit.screws[joint], fit.ratios[joint]);
        both.iter().map(joint).collect()
    };
    let (size, place) = same_frame(&shared(other), &shared(first));
    other.rescale(size);
    place
}

/// The machine of an answer in another frame. The cameras stay as they are.
fn seen_from(mut fit: Fit, place: &Isometry3<f64>) -> Fit {
    for screw in &mut fit.screws {
        *screw = moved(screw, place);
    }
    for pin in &mut fit.pins {
        pin.axis = moved(&pin.axis, place);
    }
    for point in fit.points.iter_mut().flatten() {
        *point = place * *point;
    }
    fit
}

fn moved(screw: &Screw, place: &Isometry3<f64>) -> Screw {
    Screw {
        direction: Unit::new_normalize(place * screw.direction.into_inner()),
        through: place * screw.through,
        kind: screw.kind,
    }
}
