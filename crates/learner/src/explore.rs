//! Chooses the mixed poses that the arm visits after each motor moved alone.

use crate::{
    doubts::doubted_pairs,
    pairs::paired_poses,
    wider::{USUAL, wide_turns},
};
use estimator::{Fit, Observations, best_next, examine, find_structure, fit, most_telling, refine};
use rand::{RngExt, SeedableRng, rngs::StdRng};
use std::collections::VecDeque;

/// Turns of the joints when those in doubt are moved again, as shares of the reach.
const SMALLER: f64 = 0.7;
const ELSEWHERE: f64 = 0.5;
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

    /// The answer that was found since this was last asked, for a display. An explorer that
    /// solves nothing has none.
    fn answer(&mut self) -> Option<Fit> {
        None
    }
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

    fn random_pose(&mut self, start: &[f64], reach: f64) -> Vec<f64> {
        let rng = &mut self.rng;
        start
            .iter()
            .map(|at| at + rng.random_range(-reach..reach))
            .collect()
    }

    /// The present answer with its doubts. Without one, the search starts afresh.
    fn examined(&mut self, seen: &Observations) -> Option<Fit> {
        let answer = match self.answer.take() {
            Some(answer) => Some(examine(&answer, seen, self.noise)),
            None => fit(seen, &find_structure(seen, self.noise), self.noise).ok(),
        };
        self.keep_for_display(answer.as_ref());
        answer
    }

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
    fn answer(&mut self) -> Option<Fit> {
        self.fresh.take()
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
                let rest = match self.wide_rounds {
                    0 => seen.motors[0].clone(),
                    _ => self.random_pose(&seen.motors[0], elsewhere),
                };
                self.wide_rounds += 1;
                self.wide = wide_turns(answer.as_ref(), seen, self.noise, &rest, widest).into();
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

#[cfg(test)]
mod tests {
    use super::*;
    use estimator::Track;
    use nalgebra::Point3;
    use sim::{random_arm, see_points, surface_points, webcam};

    /// A two-joint arm that one camera saw exactly, each joint alone.
    fn watched() -> Observations {
        let design = random_arm(3, 2);
        let size = [1280.0, 720.0];
        let camera = webcam(
            "test",
            Point3::new(0.9, -0.5, 0.6),
            Point3::new(0.0, 0.0, 0.25),
            60.0,
            [1280, 720],
        );
        let points = surface_points(&design, 30, 3);
        let mut poses = vec![vec![0.0; 2]];
        for joint in 0..2 {
            for turn in [-0.45, -0.3, -0.15, 0.15, 0.3, 0.45] {
                let mut pose = vec![0.0; 2];
                pose[joint] = turn;
                poses.push(pose);
            }
        }
        let views: Vec<_> = poses
            .iter()
            .map(|pose| see_points(&design, &camera, size, pose, &points))
            .collect();
        let tracks = (0..points.len())
            .map(|point| Track::new(0, views.iter().map(|view| view[point]).collect()));
        Observations {
            tracks: tracks.collect(),
            motors: poses,
            picture_sizes: vec![size],
        }
    }

    /// Looking at the answers must not change which poses are chosen.
    #[test]
    fn each_new_answer_is_given_once_and_asking_changes_no_pose() {
        let seen = watched();
        let mut asked = InformedExplorer::new(0.4, 1);
        let mut silent = InformedExplorer::new(0.4, 1);
        assert!(asked.answer().is_none(), "nothing is solved yet");
        let mut answers = 0;
        for _ in 0..8 {
            let pose = asked.next(&seen, 0.45);
            assert_eq!(pose, silent.next(&seen, 0.45));
            if asked.answer().is_some() {
                answers += 1;
                assert!(asked.answer().is_none());
            }
            if pose.is_none() {
                break;
            }
        }
        assert!(answers > 0);
    }
}
