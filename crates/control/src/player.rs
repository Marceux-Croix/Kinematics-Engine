//! Runs the legs (parts) of a plan one after the other. It can pause and go on.

use crate::grip::Grip;
use mechanism::MotorDrives;
use sequence::{Leg, Move, TipTarget};
use std::{collections::VecDeque, time::Duration};

/// What runs now.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Progress {
    /// Number of the present step in its sequence.
    pub step: usize,
    pub paused: bool,
}

/// The state of a running plan.
pub struct Player {
    /// The legs that are left, the present one first.
    legs: VecDeque<Leg>,
    /// Time since the present leg began, without pauses.
    elapsed: Duration,
    /// Set while a grip leg runs.
    grip: Option<Grip>,
    /// The gripper joint and its goal after it closed or opened. An object may keep
    /// it from the position that the plan expects.
    gripped: Option<(usize, f64)>,
    /// Whether the user paused.
    paused: bool,
    /// The step that waits for the caller to look at its tips, and their places.
    holding: Option<usize>,
    /// Arrived tips that the caller has not yet taken.
    reached: Option<Vec<TipTarget>>,
    /// From 0, stopped, to 1, full speed. Pausing slows the arm down smoothly.
    rate: f64,
}

/// A joint this close to its goal has arrived, in motor radians.
const ARRIVED: f64 = 0.006;
/// The clock of the motion waits while a joint is farther than this behind.
const BEHIND: f64 = 0.25;
/// Time to slow down for a pause, in seconds.
const SLOW_DOWN: f64 = 0.4;

impl Player {
    /// Starts a plan with these legs.
    pub fn new(legs: Vec<Leg>) -> Self {
        Self {
            legs: legs.into(),
            elapsed: Duration::ZERO,
            grip: None,
            gripped: None,
            paused: false,
            holding: None,
            reached: None,
            rate: 1.0,
        }
    }

    /// Pauses or continues.
    pub fn pause(&mut self, paused: bool) {
        self.paused = paused;
    }

    /// The tips that have just arrived. The player then waits until `go_on` or
    /// `correct`.
    pub fn take_reached(&mut self) -> Option<Vec<TipTarget>> {
        self.reached.take()
    }

    /// Stops waiting for the caller after tips arrived.
    pub fn go_on(&mut self) {
        self.holding = None;
    }

    /// Runs `legs` before the rest, and then waits for the same tips again.
    pub fn correct(&mut self, legs: Vec<Leg>, aim: Vec<TipTarget>) {
        let Some(step) = self.holding.take() else {
            return;
        };
        let count = legs.len();
        for (number, mut leg) in legs.into_iter().enumerate().rev() {
            leg.step = step;
            leg.aim = if number + 1 == count {
                aim.clone()
            } else {
                vec![]
            };
            self.legs.push_front(leg);
        }
    }

    /// Returns the present step. `None` when no leg is left and nothing waits.
    pub fn progress(&self) -> Option<Progress> {
        let step = match self.holding {
            Some(step) => step,
            None => self.legs.front()?.step,
        };
        Some(Progress {
            step,
            paused: self.paused,
        })
    }

    /// Changes `goals` for the next cycle. Returns whether everything is done.
    pub fn next(
        &mut self,
        drives: &MotorDrives,
        goals: &mut [f64],
        present: &[f64],
        seconds: f64,
    ) -> bool {
        let change = seconds / SLOW_DOWN;
        self.rate = if self.paused {
            (self.rate - change).max(0.0)
        } else {
            (self.rate + change).min(1.0)
        };
        if self.holding.is_some() {
            return false;
        }
        let Some(leg) = self.legs.front() else {
            return true;
        };
        let per_joint = drives.per_joint();
        // The object may also hold back what the gripper's motor moves besides.
        let gripper = self.gripped.map(|(joint, _)| drives.coupled(joint));
        let held = |joint: &usize| gripper.as_ref().is_some_and(|g| g.contains(joint));
        let behind = goals
            .iter()
            .zip(present)
            .enumerate()
            .filter(|(joint, _)| !held(joint))
            .map(|(joint, (goal, here))| (goal - here).abs() * per_joint[joint])
            .fold(0.0, f64::max);
        let step = Duration::from_secs_f64(seconds * self.rate);
        let done = match &leg.action {
            Move::Follow(trajectory) => {
                if behind < BEHIND {
                    self.elapsed += step;
                }
                let next = trajectory.at(self.elapsed);
                goals.copy_from_slice(&next);
                if let Some((joint, goal)) = self.gripped {
                    hold_at(drives, goals, joint, goal);
                }
                self.elapsed >= trajectory.duration() && behind < ARRIVED
            }
            Move::Wait(time) => {
                self.elapsed += step;
                self.elapsed >= *time
            }
            Move::Grip { joint, position } => {
                if self.rate > 0.0 {
                    let per = per_joint[*joint];
                    let grip = self.grip.get_or_insert_with(|| Grip::new(*position * per));
                    let (goal, done) = grip.next(present[*joint] * per);
                    let goal = goal / per;
                    hold_at(drives, goals, *joint, goal);
                    self.gripped = Some((*joint, goal));
                    done
                } else {
                    false
                }
            }
        };
        if done {
            if let Some(leg) = self.legs.pop_front().filter(|leg| !leg.aim.is_empty()) {
                self.holding = Some(leg.step);
                self.reached = Some(leg.aim);
            }
            self.elapsed = Duration::ZERO;
            self.grip = None;
        }
        self.legs.is_empty() && self.holding.is_none()
    }
}

/// Sends one joint to `goal`, and with it the joints of the same motor.
fn hold_at(drives: &MotorDrives, goals: &mut [f64], joint: usize, goal: f64) {
    let pose = drives.reach(goals, &[(joint, goal)]);
    goals.copy_from_slice(&pose);
    goals[joint] = goal;
}
