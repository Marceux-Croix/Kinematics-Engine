//! Checks a linkage by the turn of each part: does the part turn in the pictures as the machine
//! says?
//!
//! What goes in: a finished machine and the pictures of one camera. What comes out: for a part,
//! the difference between the turn that the machine expects and the turn that the pictures show
//! when nothing is known of the joints of the part. A wrong crank, a wrong pin or a part taken
//! for another one can still have a small pixel error, because the other parts, the axis and
//! the lens give way. The turn of the part on its own then shows the fault.

use crate::{
    Fit, Observations,
    bodies::{FEWEST, Scene, group_of_link},
    residuals::pixel_by_position,
};
use nalgebra::{DMatrix, DVector, Point3, Vector3};

/// The two turns may always differ by this much (radians, 1.5 degrees).
const FAR: f64 = 0.026;
/// Points cannot show a turn better than their usual error divided by the way that a turn moves
/// them in the picture. The turns may differ by this many times that. In tracks of real
/// pictures, right cranks differed by up to 3.9 times and most wrong ones by more than 5.
const UNSURE: f64 = 4.0;

/// How a part turns on its own, compared with what the machine expects.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Strayed {
    /// The size of the difference of the turns, in radians (root mean square). Only its smooth
    /// course over the movement of the motor counts, because the noise of single pictures says
    /// nothing about the machine.
    pub by: f64,
    /// The difference in radians that the errors of the points can explain.
    pub allowed: f64,
}

/// Compares the turn of a link with the one that its points show alone, in the pictures of the
/// first camera of `scene`. `data` holds the same pictures with a column for each joint of the
/// answer. `None` when the part has too few points to show its turn.
pub(crate) fn strayed(
    fit: &Fit,
    data: &Observations,
    scene: &Scene,
    link: usize,
) -> Option<Strayed> {
    let every: Vec<usize> = (0..scene.poses.len()).collect();
    let amounts = scene.amounts(1.0);
    let group = group_of_link(fit, data, &scene.poses, scene.joint, link);
    let points = group.motion.points.iter().copied();
    let (tracks, points): (Vec<usize>, Vec<_>) = group
        .tracks
        .iter()
        .copied()
        .zip(points)
        .filter(|(track, _)| data.tracks[*track].camera == 0)
        .unzip();
    if tracks.len() < FEWEST {
        return None;
    }
    let looks = scene.looks(&tracks, &every);
    let mut expected = group.motion;
    expected.points = points;
    let part = scene.part(fit, &amounts, &looks);
    let shown = part.refine_all(expected.clone())?;
    let turns = shown.turns.iter().zip(&expected.turns);
    let apart: Vec<f64> = turns.map(|(a, b)| a - b).collect();
    Some(Strayed {
        by: smooth_size(&amounts, &apart)?,
        allowed: FAR.max(UNSURE * shown.error / shift_by_turn(fit, scene, &expected.points)),
    })
}

/// Returns how many pixels the points go for one radian of turn about their middle (root mean
/// square). When the camera sees the plane of the machine from its edge, this is small.
fn shift_by_turn(fit: &Fit, scene: &Scene, points: &[Point3<f64>]) -> f64 {
    let along = fit.screws[scene.joint].direction;
    let count = points.len().max(1) as f64;
    let middle = points
        .iter()
        .map(|point| point.coords)
        .sum::<Vector3<f64>>()
        / count;
    let shift = |point: &Point3<f64>| {
        let turned = along.cross(&(point.coords - middle));
        (pixel_by_position(&fit.lenses[0], point) * turned).norm_squared()
    };
    (points.iter().map(shift).sum::<f64>() / count)
        .sqrt()
        .max(1e-9)
}

/// Returns the root mean square of a smooth curve through `values`. The curve has three powers
/// of `at`, and is zero where `at` is zero. `None` when it cannot be calculated.
fn smooth_size(at: &[f64], values: &[f64]) -> Option<f64> {
    let powers = DMatrix::from_fn(at.len(), 3, |row, power| at[row].powi(power as i32 + 1));
    let values = DVector::from_column_slice(values);
    let curve = powers.clone().svd(true, true).solve(&values, 1e-9).ok()?;
    Some((powers * curve).norm() / (at.len() as f64).sqrt())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_the_smooth_course_counts() {
        let at: Vec<f64> = (-30..=30).map(|step| 0.04 * f64::from(step)).collect();
        let with = |bend: f64, noise: f64| {
            let sign = |index: usize| {
                if index.is_multiple_of(2) {
                    noise
                } else {
                    -noise
                }
            };
            let value = |(index, a): (usize, &f64)| bend * a * a + sign(index);
            let values: Vec<f64> = at.iter().enumerate().map(value).collect();
            smooth_size(&at, &values).unwrap()
        };
        assert!(with(0.0, 0.1) < 0.01);
        assert!((with(0.1, 0.0) - with(0.1, 0.1)).abs() < 0.01);
        assert!(with(0.1, 0.0) > 0.05);
    }
}
