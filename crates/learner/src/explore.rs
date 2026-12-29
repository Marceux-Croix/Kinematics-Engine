//! Chooses the mixed poses that the arm visits after each motor moved alone.

use crate::{doubts::doubted_pairs, pairs::paired_poses};
use estimator::{Fit, Observations, best_next, examine, find_structure, fit, refine};
use rand::{RngExt, SeedableRng, rngs::StdRng};
use std::collections::VecDeque;

/// Turns of the joints when those in doubt are moved again, as shares of the reach.
const SMALLER: f64 = 0.7;
const ELSEWHERE: f64 = 0.5;

/// Chooses where the arm goes next.
pub trait Explorer {
    /// Motor positions for the next pose, or `None` when more poses would not help.
    /// Each motor stays within `reach` of its start.
    fn next(&mut self, seen: &Observations, reach: f64) -> Option<Vec<f64>>;
}

/// First turns each joint together with the one that it carries. Then tries random poses
/// on the present answer and takes the one that would shrink the errors the most. At the
/// end it moves the joints that are still in doubt again, in new mixes.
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
    /// Most times that the joints in doubt are moved again.
    pub rounds: usize,
    again: VecDeque<Vec<f64>>,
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
            rounds: 4,
            again: VecDeque::new(),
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

    /// The next pose that moves a joint in doubt, or `None` when all joints are known or
    /// more looks did not help.
    fn look_at_doubts(&mut self, seen: &Observations, reach: f64) -> Option<Vec<f64>> {
        if self.again.is_empty() && self.rounds > 0 {
            self.rounds -= 1;
            let answer = match self.answer.take() {
                Some(answer) => examine(&answer, seen, self.noise),
                // The last round did not end the doubts, so the search starts afresh.
                None => fit(seen, &find_structure(seen, self.noise), self.noise).ok()?,
            };
            for (one, other) in doubted_pairs(&answer) {
                for [first, second] in [[1.0, 1.0], [1.0, -1.0], [-1.0, 1.0], [-1.0, -1.0]] {
                    // The other joints stand elsewhere, so each part is seen from a new side.
                    let mut pose = self.random_pose(&seen.motors[0], ELSEWHERE * reach);
                    pose[one] = seen.motors[0][one] + first * SMALLER * reach;
                    pose[other] = seen.motors[0][other] + second * SMALLER * reach;
                    self.again.push_back(pose);
                }
            }
        }
        self.again.pop_front()
    }
}

impl Explorer for InformedExplorer {
    fn next(&mut self, seen: &Observations, reach: f64) -> Option<Vec<f64>> {
        let plan = || paired_poses(seen, self.noise, reach).into();
        if let Some(pose) = self.pairs.get_or_insert_with(plan).pop_front() {
            return Some(pose);
        }
        if self.chosen >= self.most {
            return self.look_at_doubts(seen, reach);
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
        if let Some(best) = best {
            self.gains.push(best.gain);
            self.errors.push(best.error);
            if best.gain > self.worth {
                return Some(poses.swap_remove(best.index));
            }
        }
        self.chosen = self.most;
        self.look_at_doubts(seen, reach)
    }
}
