//! Tells which pose would teach the most, about the whole machine or about one joint.
//!
//! What goes in: the present fit and a list of possible poses. What comes out: the pose after
//! which the place of the tip (the point farthest along the machine) would be the most certain.
//! Each candidate is added to the data as if it had been seen, and the uncertainty is
//! calculated again. No picture is needed for this, because the uncertainty depends only on
//! where points would be seen, and the fit predicts that.

use crate::{
    Fit, Observations,
    drives::moved_by,
    init::fine_options,
    parallel::side_by_side,
    residuals::{Motions, predicted},
    separate::largest_moves,
    solver::covariance,
};

/// The pose that would teach the most.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NextPose {
    /// The number of the candidate in the list.
    pub index: usize,
    /// The share by which the pose lowers the expected error of the tip, for example 0.1 for a
    /// tenth.
    pub gain: f64,
    /// Expected error of the tip now, as a share of the size of the machine.
    pub error: f64,
}

/// Returns the candidate that lowers the error of the tip the most. `candidates` are motor
/// positions, and `noise` is the usual tracking error in pixels. `None` when there is no
/// candidate or the machine has no size yet. Nothing moves.
pub fn best_next(
    fit: &Fit,
    seen: &Observations,
    noise: f64,
    candidates: &[Vec<f64>],
) -> Option<NextPose> {
    let seen = &fit.structure.as_joints(seen);
    let error = tip_error(fit, seen, noise)?;
    let after = |candidate: &Vec<f64>| {
        let moves = moved_by(candidate, &fit.structure.drives);
        tip_error(fit, &imagine(fit, seen, &moves), noise)
    };
    side_by_side(candidates, after)
        .into_iter()
        .enumerate()
        .filter_map(|(index, after)| {
            Some(NextPose {
                index,
                gain: 1.0 - after? / error,
                error,
            })
        })
        .max_by(|a, b| a.gain.total_cmp(&b.gain))
}

/// Returns the candidate that shows the axis of one motor's joint the best: the one after which its
/// direction would be the most certain. That is often a pose with the part closer to the camera, or
/// with the axis across the line of sight, because the points then go farther in the picture.
/// `None` when the motor has no solved joint or there is no candidate. Nothing moves.
pub fn best_for_motor(
    fit: &Fit,
    seen: &Observations,
    noise: f64,
    motor: usize,
    candidates: &[Vec<f64>],
) -> Option<usize> {
    let joint = fit.structure.joint_of(motor)?;
    if !fit.solved[joint] {
        return None;
    }
    let seen = &fit.structure.as_joints(seen);
    let start = fit.screw_start(joint);
    let after = |candidate: &Vec<f64>| {
        let moves = moved_by(candidate, &fit.structure.drives);
        let covariance = covariance(fit, &imagine(fit, seen, &moves), &fine_options(noise));
        covariance[(start, start)] + covariance[(start + 1, start + 1)]
    };
    side_by_side(candidates, after)
        .into_iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| a.total_cmp(b))
        .map(|(index, _)| index)
}

/// Returns the expected error of the tip, as a share of the size of the machine, from the
/// uncertainties of all solved axes. An uncertain direction counts by the distance from the
/// axis to the farthest point, and an uncertain place of the axis counts directly. For a
/// sliding joint it counts by the way that the joint goes.
fn tip_error(fit: &Fit, seen: &Observations, noise: f64) -> Option<f64> {
    let points = || fit.points.iter().flatten();
    let first = (0..fit.screws.len()).find(|&motor| fit.structure.parent[motor].is_none())?;
    let farthest = |from: &nalgebra::Point3<f64>| {
        points()
            .map(|point| (point - from).norm())
            .fold(0.0, f64::max)
    };
    let covariance = covariance(fit, seen, &fine_options(noise));
    let solved = (0..fit.solved.len()).filter(|&motor| fit.solved[motor]);
    let squares = solved.map(|motor| {
        let start = fit.screw_start(motor);
        let variance = |index: usize| covariance[(start + index, start + index)].max(0.0);
        let near = place_of(fit, motor);
        let reach = farthest(&near);
        let turned = variance(0) + variance(1);
        if fit.screws[motor].slides() {
            let travel = fit.ratios[motor] * largest_moves(seen)[motor];
            turned * travel * travel
        } else {
            turned * reach * reach + variance(2) + variance(3)
        }
    });
    let size = farthest(&place_of(fit, first));
    (size > 0.0).then(|| squares.sum::<f64>().sqrt() / size)
}

/// Returns the place on the axis of a joint nearest the points on its link.
fn place_of(fit: &Fit, motor: usize) -> nalgebra::Point3<f64> {
    let links = fit.structure.link_of_track.iter();
    let own = links.zip(&fit.points).filter(|(l, _)| **l == Some(motor));
    let own: Vec<_> = own.filter_map(|(_, point)| *point).collect();
    if own.is_empty() {
        return fit.screws[motor].through;
    }
    let middle = own.iter().map(|p| p.coords).sum::<nalgebra::Vector3<f64>>() / own.len() as f64;
    fit.screws[motor].nearest_to(&middle.into()).through
}

/// Returns the data with one more pose, in which every point is seen exactly where the fit
/// predicts it. A point counts as seen there when it was seen in the most similar pose so far.
/// `motors` holds one movement for each joint, as in the data.
pub(crate) fn imagine(fit: &Fit, seen: &Observations, motors: &[f64]) -> Observations {
    let mut seen = seen.clone();
    seen.motors.push(motors.to_vec());
    let motions = Motions::new(fit, &seen);
    let pose = seen.motors.len() - 1;
    let away = |other: usize| -> f64 {
        let pairs = seen.motors[other].iter().zip(motors);
        pairs.map(|(a, b)| (a - b).powi(2)).sum()
    };
    let similar = (0..pose).min_by(|&a, &b| away(a).total_cmp(&away(b)));
    for index in 0..seen.tracks.len() {
        let visible = similar.is_some_and(|pose| seen.tracks[index].pixels[pose].is_some());
        let pixel = (visible && fit.uses(index))
            .then(|| predicted(fit, &seen, &motions, index, pose))
            .flatten();
        seen.tracks[index].pixels.push(pixel.map(|p| [p.x, p.y]));
    }
    seen
}
