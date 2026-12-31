//! Chooses the mixed poses that the arm visits after each motor moved alone.

use crate::{
    doubts::doubted_pairs,
    pairs::paired_poses,
    places::{PLACES, random_pose, turned_pairs},
    wider::{USUAL, wide_turns},
};
use estimator::{Fit, Observations, best_next, examine, find_structure, fit, most_telling, refine};
use rand::{SeedableRng, rngs::StdRng};
use std::collections::VecDeque;

/// How far the other motors go from their start in the second round of wider turns, as a share
/// of the usual wide turn.
pub(crate) const ELSEWHERE: f64 = 0.5;
/// Most times that wider moves are planned.
const WIDE_ROUNDS: usize = 2;
/// Two answers are told apart by a pose where they differ by this many times the noise.
const TELLING: f64 = 2.0;

/// Chooses where the arm goes next.
pub trait Explorer {
    /// Motor positions for the next pose, or `None` when more poses would not help.
    /// Each motor stays within `reach` of its start.
    fn next(&mut self, seen: &Observations, reach: f64) -> Option<Vec<f64>>;

    /// A pose farther out than the usual reach, where the present answer needs one. No motor
    /// goes farther than `widest` from its start. This is asked before each `next`, and once more
    /// when `next` has no pose.
    fn farther(&mut self, seen: &Observations, widest: f64) -> Option<Vec<f64>>;

    /// A pose that is already decided and needs no new data, so the machine can go there while the
    /// pictures of the poses before are still followed. This is asked first, before `farther` and
    /// `next`. It must be the pose that they would give.
    fn planned(&mut self) -> Option<Vec<f64>> {
        None
    }

    /// The answer that was found since this was last asked. It goes to a display, and the
    /// followed places are corrected with it. An explorer that solves nothing has none, and the
    /// places then stay as they were followed.
    fn answer(&mut self) -> Option<Fit> {
        None
    }
}

/// First turns each joint together with the one that it carries. Then tries random poses
/// on the present answer and takes the one that would shrink the errors the most. At the
/// end it moves the joints that are still in doubt again, where the camera sees them best.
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
    wide: VecDeque<Vec<f64>>,
    wide_rounds: usize,
    /// Whether no joint asked for a wider turn.
    is_wide_enough: bool,
    answer: Option<Fit>,
    /// A copy of the newest solved answer, until the display takes it. It is a copy, so that
    /// showing it cannot change which answer the search goes on with.
    fresh: Option<Fit>,
}

impl InformedExplorer {
    /// `noise` is the usual tracking error in pixels, and `seed` fixes the random poses.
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
            wide: VecDeque::new(),
            wide_rounds: 0,
            is_wide_enough: false,
            answer: None,
            fresh: None,
        }
    }

    /// A pose in which each motor is at most `reach` from `start`.
    fn random_pose(&mut self, start: &[f64], reach: f64) -> Vec<f64> {
        random_pose(&mut self.rng, start, reach)
    }

    /// Drops an answer from before a camera was bumped, because it does not know the new points.
    fn forget_old_answer(&mut self, seen: &Observations) {
        self.answer = self.answer.take().filter(|answer| answer.covers(seen));
    }

    /// The present answer with its doubts. Without one, the search starts afresh.
    fn examined(&mut self, seen: &Observations) -> Option<Fit> {
        self.forget_old_answer(seen);
        let answer = match self.answer.take() {
            Some(answer) => Some(examine(&answer, seen, self.noise)),
            None => fit(seen, &find_structure(seen, self.noise), self.noise).ok(),
        };
        self.keep_for_display(answer.as_ref());
        answer
    }

    /// Keeps a copy of the answer for `answer` to hand out.
    fn keep_for_display(&mut self, answer: Option<&Fit>) {
        if let Some(answer) = answer {
            self.fresh = Some(answer.clone());
        }
    }

    /// The next pose that moves a joint in doubt, or `None` when all joints are known or
    /// more looks did not help.
    fn look_at_doubts(&mut self, seen: &Observations, reach: f64) -> Option<Vec<f64>> {
        if self.again.is_empty() && self.rounds > 0 {
            self.rounds -= 1;
            // When the last round did not end the doubts, this starts afresh.
            let answer = self.examined(seen)?;
            for pair in doubted_pairs(&answer) {
                let (noise, rng) = (self.noise, &mut self.rng);
                let turned = turned_pairs(Some(&answer), seen, noise, pair, reach, rng);
                self.again.extend(turned);
            }
        }
        self.again.pop_front()
    }
}

impl Explorer for InformedExplorer {
    fn answer(&mut self) -> Option<Fit> {
        self.fresh.take()
    }

    fn planned(&mut self) -> Option<Vec<f64>> {
        if let Some(pose) = self.pairs.as_mut()?.pop_front() {
            return Some(pose);
        }
        if self.chosen < self.most {
            return None;
        }
        self.again.pop_front().or_else(|| self.wide.pop_front())
    }

    fn farther(&mut self, seen: &Observations, widest: f64) -> Option<Vec<f64>> {
        let is_early = self.pairs.as_ref().is_none_or(|pairs| !pairs.is_empty());
        if is_early || self.chosen < self.most || !self.again.is_empty() {
            return None;
        }
        let may_plan = self.wide_rounds < WIDE_ROUNDS && !self.is_wide_enough;
        if self.wide.is_empty() && may_plan {
            // The structure in a doubted answer may be from the first few poses.
            let answer = self
                .examined(seen)
                .filter(|answer| !answer.asks_for_wider_moves())
                .or_else(|| self.examined(seen));
            let needs_more = answer.as_ref().is_none_or(Fit::asks_for_wider_moves);
            if needs_more {
                // The second time, the other motors stand elsewhere.
                let elsewhere = ELSEWHERE * USUAL * widest * self.wide_rounds as f64;
                let rests = match self.wide_rounds {
                    0 => vec![seen.motors[0].clone()],
                    _ => (0..PLACES)
                        .map(|_| self.random_pose(&seen.motors[0], elsewhere))
                        .collect(),
                };
                self.wide_rounds += 1;
                self.wide = wide_turns(answer.as_ref(), seen, self.noise, &rests, widest).into();
            } else {
                self.is_wide_enough = true;
                self.answer = answer;
            }
        }
        self.wide.pop_front()
    }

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
        self.forget_old_answer(seen);
        let answer = match &self.answer {
            Some(answer) => Some(refine(answer, seen, self.noise)),
            None => fit(seen, &find_structure(seen, self.noise), self.noise).ok(),
        };
        self.keep_for_display(answer.as_ref());
        // Without an answer yet, a random pose is the best that can be done.
        let Some(answer) = answer else {
            return Some(self.random_pose(&start, reach));
        };
        let mut poses: Vec<Vec<f64>> = (0..self.candidates)
            .map(|_| self.random_pose(&start, reach))
            .collect();
        let telling = most_telling(&answer, seen, self.noise, &poses);
        if let Some(telling) = telling.filter(|telling| telling.apart > TELLING) {
            // Both answers must be solved again, so the next search starts afresh.
            return Some(poses.swap_remove(telling.index));
        }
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
