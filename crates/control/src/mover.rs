//! The one motion that the arm makes now, whatever asked for it: a drag, a jog or a plan.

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
    /// The learned description of the machine.
    pub model: &'a Mechanism,
    /// Tells how near a pose is to contact.
    pub checker: &'a ContactChecker<'a>,
}

/// Holds the present motion. A new kind of request replaces it.
#[derive(Default)]
pub struct Mover {
    motion: Motion,
}

/// The kind of the present motion.
#[derive(Default)]
enum Motion {
    /// Nothing moves.
    #[default]
    Rest,
    /// Joints go where the user drags them.
    Drag(Vec<Option<f64>>),
    /// A control is held.
    Jog(Jogging),
    /// Planned legs run.
    Plan {
        player: Player,
        /// The planned part starts after the preview.
        wait: Duration,
        /// Where the joints were last told to go.
        goals: Vec<f64>,
    },
}

/// Why a motion ended before its goal.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Blocked {
    /// The arm would touch something.
    Contact,
    /// A joint would leave its range.
    EndOfRange,
}

impl Blocked {
    /// Returns the reason in words for the user.
    pub fn words(self) -> &'static str {
        match self {
            Self::Contact => "The machine stopped, because it would touch something.",
            Self::EndOfRange => "The machine cannot move farther that way.",
        }
    }
}

/// The result of one control cycle.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Cycle {
    /// Where each joint must go now. `None` leaves it where it is.
    pub goals: Vec<Option<f64>>,
    /// Set when the motion ended early. The goals then hold the arm where it is.
    pub blocked: Option<Blocked>,
    /// A planned motion ended in this cycle.
    pub finished: bool,
    /// Tips that have just arrived. The motion waits until `go_on` or `correct`.
    pub reached: Option<Vec<TipTarget>>,
}

/// A dragged joint this close to its goal has arrived, in motor radians.
const ARRIVED: f64 = 0.004;

impl Mover {
    /// Sends one joint toward a position, cut to its range. Other dragged joints go on. Ignored for
    /// a passive joint, a joint without a motor or a position that is not a finite number. Replaces
    /// another kind of motion.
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

    /// Starts or continues a jog. Must be called again and again while the control is held.
    pub fn jog(&mut self, wanted: Jog, present: &[f64], now: Duration) {
        match &mut self.motion {
            Motion::Jog(jogging) => jogging.go_on(wanted, now),
            _ => self.motion = Motion::Jog(Jogging::new(wanted, present, now)),
        }
    }

    /// Ends a jog. Other motions go on.
    pub fn end_jog(&mut self) {
        if matches!(self.motion, Motion::Jog(_)) {
            self.motion = Motion::Rest;
        }
    }

    /// Starts a plan that begins at the pose `present`, after `wait` (the time of the preview).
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

    /// Lets the plan continue after the tips arrived.
    pub fn go_on(&mut self) {
        if let Motion::Plan { player, .. } = &mut self.motion {
            player.go_on();
        }
    }

    /// Runs `legs` as a correction, and then waits for the same tips again. Ignored when no plan
    /// waits.
    pub fn correct(&mut self, legs: Vec<Leg>, aim: Vec<TipTarget>) {
        if let Motion::Plan { player, .. } = &mut self.motion {
            player.correct(legs, aim);
        }
    }

    /// Pauses or continues a plan. The arm slows down and speeds up smoothly.
    pub fn pause(&mut self, paused: bool) {
        if let Motion::Plan { player, .. } = &mut self.motion {
            player.pause(paused);
        }
    }

    /// Ends the motion.
    pub fn stop(&mut self) {
        self.motion = Motion::Rest;
    }

    /// Whether there is no motion.
    pub fn is_resting(&self) -> bool {
        matches!(self.motion, Motion::Rest)
    }

    /// Returns the step of the plan that runs. `None` without a plan.
    pub fn progress(&self) -> Option<Progress> {
        match &self.motion {
            Motion::Plan { player, .. } => player.progress(),
            _ => None,
        }
    }

    /// Returns the goals for the next `seconds`, from the measured joint positions `present`. `now`
    /// is on the same clock as the `now` of `jog`. A blocked or finished motion ends here.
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
