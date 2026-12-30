//! Joins the answers of several cameras to one answer, and chooses which camera leads.
//!
//! What goes in: one `Fit` for each camera, which it learned alone, in its own frame and its
//! own size. What comes out: one `Fit` with all cameras and all points. No point is followed by
//! two cameras, but all cameras watch the same joints. So the axes of the joints that both know
//! show how one answer lies on the other. The step is needed because a second camera sees parts
//! that the first cannot see, and because it sees motion toward the first one.

use crate::{
    Fit, Observations, Screw,
    align::same_frame,
    join_branches::lay_branches,
    lend_branch::{settle_branches, whole_cost},
    parallel::side_by_side,
};
use nalgebra::{Isometry3, Point3, Unit};

/// Returns the camera with the most sightings, the first one when several are equal. The answer
/// starts from it.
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

/// Returns the same data with camera `other` and camera 0 in each other's place. All steps use
/// the frame of camera 0, so this makes `other` the leader.
pub(crate) fn with_first(seen: &Observations, other: usize) -> Observations {
    let mut seen = seen.clone();
    seen.picture_sizes.swap(0, other);
    for track in &mut seen.tracks {
        track.camera = swapped(track.camera, other);
    }
    seen
}

/// Returns the number that a camera has in the data of `with_first`.
pub(crate) fn swapped(camera: usize, other: usize) -> usize {
    match camera {
        0 => other,
        camera if camera == other => 0,
        camera => camera,
    }
}

/// Undoes `with_first` on an answer: gives the cameras their own numbers again, and expresses
/// the whole machine in the frame of the camera that is camera 0 again.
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

/// Adds the answer that `camera` learned alone (`other`) to the answer of the cameras before it
/// (`first`). A joint that only `other` knows is taken from there. When the two know fewer than
/// two joints in common, their places cannot be compared, and `first` comes back unchanged.
pub(crate) fn join(first: Fit, mut other: Fit, seen: &Observations, camera: usize) -> Fit {
    const FEWEST_SHARED: usize = 2;
    let both: Vec<usize> = (0..first.solved.len())
        .filter(|&motor| first.solved[motor] && other.solved[motor])
        .collect();
    if both.len() < FEWEST_SHARED {
        return first;
    }
    // The solution for the other camera alone may also have moved that camera. Afterwards,
    // `other` is in the frame of its own camera.
    let own = other.to_camera[camera];
    other = seen_from(other, &own);
    let had_one_camera = camera == 1;
    let laid_by = |by: Option<usize>| -> Option<Fit> {
        let (mut first, mut other) = (first.clone(), other.clone());
        let place = lay_branches(&mut first, &mut other, &both, !had_one_camera, by)?;
        let (ours, theirs) = put_together(first, &other, &both, seen, camera, &place);
        Some(settle_branches(ours, &theirs, seen, camera))
    };
    // Either camera can be wrong about most branches. One branch that both have right is enough
    // to find how the cameras are placed. So each branch is tried as the one to trust, then all
    // of them together, and the lowest error over all points decides.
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

/// Makes one answer from two. `place` moves the other answer onto the first. Returns two
/// versions with the same cameras and points: the first has the axes of `first` for the joints
/// in `both`, the second has those of `other`.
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

/// Lays the whole other machine on the first with one size factor for all of it. It changes the
/// size of `other` and returns the place that moves it onto the first.
fn lay_whole(first: &Fit, other: &mut Fit, both: &[usize]) -> Isometry3<f64> {
    let shared = |fit: &Fit| -> Vec<(Screw, f64)> {
        let joint = |&joint: &usize| (fit.screws[joint], fit.ratios[joint]);
        both.iter().map(joint).collect()
    };
    let (size, place) = same_frame(&shared(other), &shared(first));
    other.rescale(size);
    place
}

/// Returns the machine of an answer in another frame, moved by `place`. The camera places in it
/// do not change.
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

/// Returns an axis moved by `place`.
fn moved(screw: &Screw, place: &Isometry3<f64>) -> Screw {
    Screw {
        direction: Unit::new_normalize(place * screw.direction.into_inner()),
        through: place * screw.through,
        kind: screw.kind,
    }
}
