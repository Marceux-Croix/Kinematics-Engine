//! The one motion that the arm makes now, whatever asked for it.

use crate::{
    hold::may_go_on,
    jog::{Jog, Jogging},
    player::{Player, Progress},
};
use mechanism::{Mechanism, MotorDrives, passive_joints};
use motion::ContactChecker;
use sequence::{Leg, TipTarget};
use std::time::Duration;

/// What a motion must respect.
pub struct Scene<'a> {
    pub model: &'a Mechanism,
    pub checker: &'a ContactChecker<'a>,
}

#[derive(Default)]
pub struct Mover {
    motion: Motion,
}

#[derive(Default)]
enum Motion {
    #[default]
    Rest,
    /// Joints go where the user drags them.
    Drag(Vec<Option<f64>>),
    Jog(Jogging),
    Plan {
        player: Player,
        /// The planned part starts after the preview.
        wait: Duration,
        goals: Vec<f64>,
    },
}

/// Why a motion ended before its goal.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Blocked {
    Contact,
    EndOfRange,
}

impl Blocked {
    pub fn words(self) -> &'static str {
        match self {
            Self::Contact => "The machine stopped, because it would touch something.",
            Self::EndOfRange => "The machine cannot move farther that way.",
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Cycle {
    /// Where each joint must go now. `None` leaves it where it is.
    pub goals: Vec<Option<f64>>,
    pub blocked: Option<Blocked>,
    /// A planned motion ended in this cycle.
    pub finished: bool,
    /// Tips that have just arrived. The motion waits until `go_on` or `correct`.
    pub reached: Option<Vec<TipTarget>>,
}

/// A dragged joint this close to its goal has arrived, in motor radians.
const ARRIVED: f64 = 0.004;

impl Mover {
    /// Sends one joint straight to a position. Other dragged joints go on.
    pub fn drag(&mut self, scene: &Scene, joint: usize, position: f64) {
        let Some(range) = scene.model.joints.get(joint).map(|j| j.range.value) else {
            return;
        };
        // A passive joint follows the driven ones and takes no goal of its own.
        if passive_joints(scene.model).contains(&joint) {
            return;
        }
        let drives = MotorDrives::of(scene.model);
        if !position.is_finite() || !drives.is_driven(joint) {
            return;
        }
        if !matches!(self.motion, Motion::Drag(_)) {
            self.motion = Motion::Drag(vec![None; scene.model.joints.len()]);
        }
        if let Motion::Drag(goals) = &mut self.motion {
            // Joints of one motor follow the joint that was dragged last.
            for other in drives.coupled(joint) {
                goals[other] = None;
            }
            goals[joint] = Some(position.clamp(range[0], range[1]));
        }
    }

    /// Must be called again and again while the control is held.
    pub fn jog(&mut self, wanted: Jog, present: &[f64], now: Duration) {
        match &mut self.motion {
            Motion::Jog(jogging) => jogging.go_on(wanted, now),
            _ => self.motion = Motion::Jog(Jogging::new(wanted, present, now)),
        }
    }

    pub fn end_jog(&mut self) {
        if matches!(self.motion, Motion::Jog(_)) {
            self.motion = Motion::Rest;
        }
    }

    /// Runs a plan that begins at the present pose.
    pub fn run(&mut self, legs: Vec<Leg>, wait: Duration, present: &[f64]) {
        self.motion = Motion::Plan {
            player: Player::new(legs),
            wait,
            goals: present.to_vec(),
        };
    }

    /// Whether a plan runs or waits.
    pub fn is_planned(&self) -> bool {
        matches!(self.motion, Motion::Plan { .. })
    }

    /// The rest of the plan follows the tips that arrived.
    pub fn go_on(&mut self) {
        if let Motion::Plan { player, .. } = &mut self.motion {
            player.go_on();
        }
    }

    /// Runs a correction, and then waits for the same tips again.
    pub fn correct(&mut self, legs: Vec<Leg>, aim: Vec<TipTarget>) {
        if let Motion::Plan { player, .. } = &mut self.motion {
            player.correct(legs, aim);
        }
    }

    pub fn pause(&mut self, paused: bool) {
        if let Motion::Plan { player, .. } = &mut self.motion {
            player.pause(paused);
        }
    }

    pub fn stop(&mut self) {
        self.motion = Motion::Rest;
    }

    pub fn is_resting(&self) -> bool {
        matches!(self.motion, Motion::Rest)
    }

    pub fn progress(&self) -> Option<Progress> {
        match &self.motion {
            Motion::Plan { player, .. } => player.progress(),
            _ => None,
        }
    }

    /// The goals for the next `seconds`, from the measured joint positions.
    pub fn cycle(&mut self, scene: &Scene, present: &[f64], now: Duration, seconds: f64) -> Cycle {
        let mut cycle = Cycle {
            goals: vec![None; present.len()],
            ..Cycle::default()
        };
        let drives = MotorDrives::of(scene.model);
        let per_joint = drives.per_joint();
        match &mut self.motion {
            Motion::Rest => {}
            Motion::Drag(goals) => {
                for ((goal, here), per) in goals.iter_mut().zip(present).zip(&per_joint) {
                    *goal = goal.filter(|goal| (goal - here).abs() * per > ARRIVED);
                }
                let asked: Vec<(usize, f64)> = goals
                    .iter()
                    .enumerate()
                    .filter_map(|(joint, goal)| Some((joint, (*goal)?)))
                    .collect();
                let wanted = drives.reach(present, &asked);
                if takes_out_of_range(scene.model, present, &wanted, &asked) {
                    cycle.blocked = Some(Blocked::EndOfRange);
                } else if may_go_on(scene.checker, &per_joint, present, &wanted) {
                    for (joint, _) in asked {
                        for other in drives.coupled(joint) {
                            cycle.goals[other] = Some(wanted[other]);
                        }
                    }
                } else {
                    cycle.blocked = Some(Blocked::Contact);
                }
            }
            Motion::Jog(jogging) => {
                let present = &followed(scene.model, present, jogging.goals());
                if jogging.is_released(now) {
                    self.motion = Motion::Rest;
                    cycle.goals = present.iter().copied().map(Some).collect();
                } else if let Some(goals) = jogging.next(scene.model, present, seconds) {
                    let ahead = further(present, &goals);
                    if may_go_on(scene.checker, &per_joint, present, &ahead) {
                        cycle.goals = goals.into_iter().map(Some).collect();
                    } else {
                        cycle.blocked = Some(Blocked::Contact);
                    }
                } else {
                    cycle.blocked = Some(Blocked::EndOfRange);
                }
            }
            Motion::Plan {
                player,
                wait,
                goals,
            } => {
                if wait.is_zero() {
                    let present = followed(scene.model, present, goals);
                    cycle.finished = player.next(&drives, goals, &present, seconds);
                    cycle.reached = player.take_reached();
                    cycle.goals = goals.iter().copied().map(Some).collect();
                } else {
                    *wait = wait.saturating_sub(Duration::from_secs_f64(seconds));
                }
            }
        }
        if cycle.blocked.is_some() {
            cycle.goals = present.iter().copied().map(Some).collect();
        }
        let arrived =
            matches!(&self.motion, Motion::Drag(goals) if goals.iter().all(Option::is_none));
        if cycle.blocked.is_some() || cycle.finished || arrived {
            self.motion = Motion::Rest;
        }
        cycle
    }
}

/// Whether a joint that only follows another one would leave its range.
fn takes_out_of_range(
    model: &Mechanism,
    present: &[f64],
    wanted: &[f64],
    asked: &[(usize, f64)],
) -> bool {
    // Readings scatter a little, also at the end of the range.
    const SCATTER: f64 = 1e-9;
    model.joints.iter().enumerate().any(|(index, joint)| {
        let [low, high] = joint.range.value;
        let outside = |p: f64| (low - p).max(p - high).max(0.0);
        let follows = !asked.iter().any(|a| a.0 == index);
        follows && outside(wanted[index]) > outside(present[index]) + SCATTER
    })
}

/// The measured positions as a motion may compare them with its goals: a passive
/// joint counts as where its goal is, because no motor can bring it there sooner.
fn followed(model: &Mechanism, present: &[f64], goals: &[f64]) -> Vec<f64> {
    let mut seen = present.to_vec();
    for joint in passive_joints(model) {
        seen[joint] = goals[joint];
    }
    seen
}

/// Goals of a slow motion lie close to the arm, so the look ahead goes on in the
/// same direction.
fn further(present: &[f64], goals: &[f64]) -> Vec<f64> {
    const TIMES: f64 = 4.0;
    let pairs = present.iter().zip(goals);
    pairs
        .map(|(here, goal)| here + TIMES * (goal - here))
        .collect()
}
