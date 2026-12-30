//! Turns a recording of a person moving the arm by hand into a step of a sequence.

use crate::{Action, Step};
use std::time::Duration;

/// Motor positions over time while a person guides the arm.
#[derive(Clone, Debug, Default)]
pub struct Recording {
    /// Names (addresses) of the motors, in the order of the positions.
    motors: Vec<String>,
    /// Time and motor positions, in radians.
    samples: Vec<(Duration, Vec<f64>)>,
}

/// Slower change than this between samples, in radians, counts as resting.
const RESTING: f64 = 0.002;
/// Largest error that thinning may add to a motor position, in radians.
const THIN: f64 = 0.004;

impl Recording {
    /// Starts an empty recording of these motors.
    pub fn new(motors: Vec<String>) -> Self {
        Self {
            motors,
            samples: vec![],
        }
    }

    /// Adds the motor positions at `time`, in radians, in the order of the motor names. Times must
    /// not go backward.
    pub fn add(&mut self, time: Duration, positions: &[f64]) {
        self.samples.push((time, positions.to_vec()));
    }

    /// The path that was shown, without the rests at its start and end. `None`
    /// when the arm was not moved.
    pub fn into_step(self, name: &str) -> Option<Step> {
        let moved = |pair: &[(Duration, Vec<f64>)]| {
            let changes = pair[0].1.iter().zip(&pair[1].1).map(|(a, b)| (a - b).abs());
            changes.fold(0.0, f64::max) > RESTING
        };
        let first = self.samples.windows(2).position(moved)?;
        let last = self.samples.windows(2).rposition(moved)? + 1;
        let kept = &self.samples[first..=last];
        let seconds = (kept[kept.len() - 1].0 - kept[0].0).as_secs_f64();
        let points: Vec<Vec<f64>> = kept
            .iter()
            .map(|(_, positions)| positions.clone())
            .collect();
        Some(Step {
            name: name.into(),
            action: Action::Path {
                motors: self.motors,
                points: thin_out(&points, THIN),
                seconds,
            },
        })
    }
}

/// Leaves out points that lie on a straight line between their neighbors, to within `allowed` (the
/// method of Ramer, Douglas and Peucker). The first and last point stay. `allowed` has the unit of
/// the positions.
pub fn thin_out(points: &[Vec<f64>], allowed: f64) -> Vec<Vec<f64>> {
    let mut keep = vec![false; points.len()];
    if let (Some(first), true) = (keep.first_mut(), points.len() > 1) {
        *first = true;
        mark(points, 0, points.len() - 1, allowed, &mut keep);
    } else {
        return points.to_vec();
    }
    let kept = points.iter().zip(keep).filter(|(_, keep)| *keep);
    kept.map(|(point, _)| point.clone()).collect()
}

/// Marks the points to keep between `from` and `to`, and `to` itself: splits at the point farthest
/// off the straight line while it is farther than `allowed`.
fn mark(points: &[Vec<f64>], from: usize, to: usize, allowed: f64, keep: &mut [bool]) {
    keep[to] = true;
    let farthest = (from + 1..to)
        .map(|index| (off_line(&points[index], &points[from], &points[to]), index))
        .max_by(|a, b| a.0.total_cmp(&b.0));
    if let Some((distance, index)) = farthest.filter(|(distance, _)| *distance > allowed) {
        debug_assert!(distance.is_finite());
        mark(points, from, index, allowed, keep);
        mark(points, index, to, allowed, keep);
    }
}

/// Returns the distance of `point` from the straight line piece between `from` and `to`, over all
/// motors together.
fn off_line(point: &[f64], from: &[f64], to: &[f64]) -> f64 {
    let along: Vec<f64> = from.iter().zip(to).map(|(a, b)| b - a).collect();
    let away: Vec<f64> = from.iter().zip(point).map(|(a, p)| p - a).collect();
    let length: f64 = along.iter().map(|v| v * v).sum();
    let dot: f64 = along.iter().zip(&away).map(|(a, b)| a * b).sum();
    let share = if length > 0.0 {
        (dot / length).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let rest = away
        .iter()
        .zip(&along)
        .map(|(p, a)| (p - share * a).powi(2));
    rest.sum::<f64>().sqrt()
}
