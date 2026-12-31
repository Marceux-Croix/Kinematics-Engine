//! Tells how far an axis turns when all points of its part slip together.
//!
//! What goes in: a finished answer and the observations. What comes out: for each joint, the
//! turn of its axis. On a plain surface the followed points can slip together while the part
//! turns. Every part of the data then gives the same wrong axis, so the agreement check cannot
//! see it. How much it matters follows from the points, the camera and the moves, and one linear
//! step of the solver tells it.

use crate::{
    Fit, Observations,
    solver::{Options, changes_for},
};
use nalgebra::Vector2;

/// The slip in pixels for each unit of blur of a rough place, at the largest turn of the joint.
const SLIP: f64 = 1.0;

/// A place with a larger blur than this is rough. The tracker gives this blur to a place that it
/// could not make sharp.
const ROUGH: f64 = 2.5;

/// The ways to slip for each joint: to the right and down, growing with the turn or with its
/// square.
const WAYS: usize = 4;

/// Returns for each joint the largest turn (radians) of its axis when all points of its part
/// slip in one of the ways.
pub(crate) fn tilt_by_slip(fit: &Fit, seen: &Observations, options: &Options) -> Vec<f64> {
    let joints = fit.screws.len();
    let position = |joint: usize, pose: usize| fit.ratios[joint] * seen.moved(pose, joint);
    let farthest = |joint: usize| {
        let all = (0..seen.motors.len()).map(|pose| position(joint, pose).abs());
        all.fold(0.0, f64::max)
    };
    let farthest: Vec<f64> = (0..joints).map(farthest).collect();
    let changes = changes_for(fit, seen, options, WAYS * joints, |number, track, pose| {
        let (joint, way) = (number / WAYS, number % WAYS);
        if fit.structure.link_of_track[track] != Some(joint) || farthest[joint] == 0.0 {
            return None;
        }
        let share = position(joint, pose) / farthest[joint];
        let grown = if way < 2 { share } else { share * share };
        let mut slip = Vector2::zeros();
        slip[way % 2] = SLIP * roughness(seen.tracks[track].blur_at(pose)) * grown;
        Some(slip)
    });
    let tilt = |joint: usize| {
        let start = fit.screw_start(joint);
        let of_way = |way: usize| {
            let change = changes.column(joint * WAYS + way);
            change[start].hypot(change[start + 1])
        };
        (0..WAYS).map(of_way).fold(0.0, f64::max)
    };
    (0..joints).map(tilt).collect()
}

/// Returns the blur of a rough place, and 0 for a sharper one. A place with some detail stays on
/// its part, so it does not slip.
fn roughness(blur: f64) -> f64 {
    if blur > ROUGH { blur } else { 0.0 }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        Track,
        init::fine_options,
        residuals::{Motions, predicted},
        solver::solve,
        test_arm::{JOINTS, arm},
    };

    /// A rough place. It slips by this many pixels.
    const BLUR: f64 = 4.0;

    /// What the camera sees of the small arm. The points of the last part slip to the right by
    /// `slip` pixels while its joint turns to the end.
    fn seen(fit: &Fit, slip: f64) -> Observations {
        let turn = |pose: usize, joint: usize| 0.5 * ((pose * 7 + joint * 3) as f64).sin();
        let mut motors = vec![vec![0.0; JOINTS]];
        motors.extend((1..40).map(|pose| (0..JOINTS).map(|joint| turn(pose, joint)).collect()));
        let mut seen = Observations {
            picture_sizes: vec![[1280.0, 720.0]],
            tracks: vec![Track::new(0, vec![Some([0.0; 2]); motors.len()]); fit.points.len()],
            motors,
        };
        let motions = Motions::new(fit, &seen);
        let farthest = seen.motors.iter().map(|m| m[JOINTS - 1].abs());
        let farthest = farthest.fold(0.0, f64::max);
        let mut pixels: Vec<Vec<_>> = vec![];
        for track in 0..fit.points.len() {
            let is_last = fit.structure.link_of_track[track] == Some(JOINTS - 1);
            let own = (0..seen.motors.len()).map(|pose| {
                let place = predicted(fit, &seen, &motions, track, pose)?;
                let share = seen.motors[pose][JOINTS - 1] / farthest;
                let off = if is_last { slip * share } else { 0.0 };
                Some([place.x + off, place.y])
            });
            pixels.push(own.collect());
        }
        for (track, pixels) in seen.tracks.iter_mut().zip(pixels) {
            track.blur = vec![BLUR; pixels.len()];
            track.pixels = pixels;
        }
        seen
    }

    #[test]
    fn the_axis_turns_as_far_as_the_calculation_says() {
        let truth = arm();
        // All joints but the last one stay where they are, so that only its axis answers.
        let options = fine_options(0.4);
        let told = tilt_by_slip(&truth, &seen(&truth, 0.0), &options)[JOINTS - 1];
        let slipped = solve(truth.clone(), &seen(&truth, 0.2), &options);
        let turned = slipped.screws[JOINTS - 1]
            .direction
            .angle(&truth.screws[JOINTS - 1].direction);
        let told = told / BLUR;
        println!("told {told:.4} for one pixel, {turned:.4} for 0.2 pixels");
        assert!(turned > 0.0 && turned < 0.2 * told * 1.3);
        // The answer names the worst way, and this one is not much better.
        assert!(turned > 0.2 * told * 0.2);
    }

    #[test]
    fn sharp_places_do_not_slip() {
        let truth = arm();
        let mut seen = seen(&truth, 0.0);
        for track in &mut seen.tracks {
            track.blur.fill(ROUGH);
        }
        assert_eq!(
            tilt_by_slip(&truth, &seen, &fine_options(0.4)),
            [0.0; JOINTS]
        );
    }
}
