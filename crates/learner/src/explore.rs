//! Chooses the mixed poses that the arm visits after each motor moved alone.

use crate::pairs::paired_poses;
use estimator::{Fit, Observations, best_next, find_structure, fit, refine};
use rand::{RngExt, SeedableRng, rngs::StdRng};
use std::collections::VecDeque;

/// Chooses where the arm goes next.
pub trait Explorer {
    /// Motor positions for the next pose, or `None` when more poses would not help.
    /// Each motor stays within `reach` of its start.
    fn next(&mut self, seen: &Observations, reach: f64) -> Option<Vec<f64>>;
}

/// First turns each joint together with the one that it carries. Then tries random poses
/// on the present answer and takes the one that would shrink the errors the most.
pub struct InformedExplorer {
    /// Usual tracking error in pixels.
    pub noise: f64,
    pub candidates: usize,
    /// Most poses that are chosen by the present answer.
    pub most: usize,
    /// A pose that shrinks the errors by less than this share is not worth its time.
    pub worth: f64,
    /// The share by which each chosen pose was expected to shrink the errors.
    pub gains: Vec<f64>,
    /// The expected error of the tip before each one, as a share of the arm's size.
    pub errors: Vec<f64>,
    rng: StdRng,
    /// Poses that turn two joints, once they are planned. The order of the joints shows
    /// only when several move.
    pairs: Option<VecDeque<Vec<f64>>>,
    chosen: usize,
    answer: Option<Fit>,
}

impl InformedExplorer {
    pub fn new(noise: f64, seed: u64) -> Self {
        Self {
            noise,
            candidates: 16,
            most: 6,
            worth: 0.01,
            gains: vec![],
            errors: vec![],
            rng: StdRng::seed_from_u64(seed),
            pairs: None,
            chosen: 0,
            answer: None,
        }
    }

    fn random_pose(&mut self, start: &[f64], reach: f64) -> Vec<f64> {
        let rng = &mut self.rng;
        start
            .iter()
            .map(|at| at + rng.random_range(-reach..reach))
            .collect()
    }
}

impl Explorer for InformedExplorer {
    fn next(&mut self, seen: &Observations, reach: f64) -> Option<Vec<f64>> {
        let plan = || paired_poses(seen, self.noise, reach).into();
        if let Some(pose) = self.pairs.get_or_insert_with(plan).pop_front() {
            return Some(pose);
        }
        if self.chosen == self.most {
            return None;
        }
        self.chosen += 1;
        let start = seen.motors[0].clone();
        let answer = match &self.answer {
            Some(answer) => Some(refine(answer, seen, self.noise)),
            None => fit(seen, &find_structure(seen, self.noise), self.noise).ok(),
        };
        // Without an answer yet, a random pose is the best that can be done.
        let Some(answer) = answer else {
            return Some(self.random_pose(&start, reach));
        };
        let mut poses: Vec<Vec<f64>> = (0..self.candidates)
            .map(|_| self.random_pose(&start, reach))
            .collect();
        let best = best_next(&answer, seen, self.noise, &poses);
        self.answer = Some(answer);
        let best = best?;
        self.gains.push(best.gain);
        self.errors.push(best.error);
        (best.gain > self.worth).then(|| poses.swap_remove(best.index))
    }
}
