//! Tells which pose would settle the question when several machines explain the pictures.
//!
//! Each answer that is still possible predicts where every point goes. The best pose is the
//! one in which the predictions differ the most (Bongard, Zykov and Lipson, 2006).

use crate::{Fit, Observations, drives::moved_by, next_pose::imagine, parallel::side_by_side};

/// A point counts at most this many times the noise, so that one wild point does not
/// decide.
const MOST: f64 = 30.0;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TellingPose {
    /// The best candidate.
    pub index: usize,
    /// How far apart the answers put a point there, as a usual number of times the noise.
    pub apart: f64,
}

/// The candidate on which `fit` and its `others` disagree the most. `candidates` are motor
/// positions, and `noise` is the usual tracking error in pixels. `None` when no other answer
/// is possible.
pub fn most_telling(
    fit: &Fit,
    seen: &Observations,
    noise: f64,
    candidates: &[Vec<f64>],
) -> Option<TellingPose> {
    if fit.others.is_empty() {
        return None;
    }
    let apart = |motors: &Vec<f64>| -> f64 {
        let first = places(fit, seen, motors);
        let others = fit.others.iter();
        let each = others.map(|other| usual_distance(&first, &places(other, seen, motors), noise));
        each.sum::<f64>() / fit.others.len() as f64
    };
    side_by_side(candidates, apart)
        .into_iter()
        .enumerate()
        .map(|(index, apart)| TellingPose { index, apart })
        .max_by(|a, b| a.apart.total_cmp(&b.apart))
}

/// Where an answer expects each point.
fn places(fit: &Fit, seen: &Observations, motors: &[f64]) -> Vec<Option<[f64; 2]>> {
    let seen = fit.structure.as_joints(seen);
    let imagined = imagine(fit, &seen, &moved_by(motors, &fit.structure.drives));
    let tracks = imagined.tracks.iter();
    tracks
        .map(|track| track.pixels.last().copied().flatten())
        .collect()
}

fn usual_distance(one: &[Option<[f64; 2]>], other: &[Option<[f64; 2]>], noise: f64) -> f64 {
    let both = one.iter().zip(other);
    let squares: Vec<f64> = both
        .filter_map(|(a, b)| {
            let ([x, y], [u, v]) = ((*a)?, (*b)?);
            Some(((x - u).hypot(y - v) / noise).min(MOST).powi(2))
        })
        .collect();
    (squares.iter().sum::<f64>() / squares.len().max(1) as f64).sqrt()
}
