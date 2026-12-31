//! After the arm rests at tips that the user named, looks at them and corrects what
//! is left, at most three times.

use super::*;
use crate::{
    correcting::{Correcting, NO_HELP, Next},
    looking::Network,
    tip_look::TipLook,
};
use motion::Sighted;
use nalgebra::Point3;
use sequence::TipTarget;
use std::sync::mpsc;

/// The arm stands this long before a look, so that nothing swings.
const SETTLE: Duration = Duration::from_millis(400);

/// What the user is told when a tip stays off its place on a machine whose motors only count.
const LOST_STEPS: &str = "The camera sees the tip far from where the motor counts put it, so the machine stopped. A motor probably lost steps. Learn the machine again before you go on.";

/// The work on the tips of one move after it arrived.
pub(super) struct Correction {
    correcting: Correcting,
    aim: Vec<TipTarget>,
    stage: Stage,
}

/// Where that work stands.
enum Stage {
    /// Waits since this time for the arm to stop swinging.
    Settling(Instant),
    /// Waits for the cameras' answer about the tips.
    Looking(mpsc::Receiver<Vec<Option<Sighted>>>),
    /// Waits for the planner.
    Planning,
    /// The small correcting move runs.
    Moving,
}

/// Whether a tip stays off its place although the cameras tried to help, on a machine on which a
/// motor only counts its steps.
pub(super) fn may_have_lost_steps(next: &Next, motors: &[MotorInfo]) -> bool {
    *next == Next::Keep(Some(NO_HELP)) && motors.iter().any(|motor| motor.counts_position)
}

impl Arm {
    /// The tips of a planned move have arrived.
    pub(super) fn arrived(&mut self, aim: Vec<TipTarget>) {
        let again = self.correction.take().filter(|old| old.aim == aim);
        let correcting = again.map_or_else(
            || {
                let places = aim.iter().map(|t| (t.tip, Point3::from(t.place)));
                Correcting::new(places.collect())
            },
            |old| old.correcting,
        );
        self.correction = Some(Correction {
            correcting,
            aim,
            stage: Stage::Settling(Instant::now()),
        });
    }

    /// Goes one step further in the correction, when the stage before is done.
    pub(super) fn follow_correction(&mut self) {
        // Another motion, or Stop, ends it.
        if !self.mover.is_planned() {
            self.correction = None;
        }
        let Some(correction) = &mut self.correction else {
            return;
        };
        match &correction.stage {
            Stage::Settling(since) if since.elapsed() >= SETTLE => {
                let may = correction.correcting.may_correct();
                let tips = correction.aim.iter().map(|target| target.tip).collect();
                match self.tip_look(tips).filter(|_| may) {
                    Some(look) => {
                        let seen = look.start();
                        self.set_stage(Stage::Looking(seen));
                    }
                    None => self.stay(None),
                }
            }
            Stage::Looking(seen) => match seen.try_recv() {
                Ok(seen) => self.decide(&seen),
                Err(mpsc::TryRecvError::Disconnected) => self.stay(None),
                Err(mpsc::TryRecvError::Empty) => {}
            },
            _ => {}
        }
    }

    /// Changes the stage of the present correction.
    fn set_stage(&mut self, stage: Stage) {
        if let Some(correction) = &mut self.correction {
            correction.stage = stage;
        }
    }

    /// Keeps the pose, and lets the rest of the plan run.
    fn stay(&mut self, words: Option<&str>) {
        if let Some(words) = words {
            self.notice = Some(words.into());
        }
        self.correction = None;
        self.mover.go_on();
    }

    /// `None` without a learned machine that a camera can still see.
    fn tip_look(&self, tips: Vec<usize>) -> Option<TipLook> {
        let model = self.knowledge.model.clone()?;
        let seeing = |camera: &usize| !self.bumped.contains(camera);
        if !self.knowledge.learned || !(0..self.cameras.len()).any(|c| seeing(&c)) {
            return None;
        }
        let reference = joints_at(&model, |motor| {
            let index = model.actuators.iter().position(|a| a.address == *motor)?;
            self.knowledge.reference.get(index).copied()
        });
        let reference = with_passive(&model, reference).into_iter();
        let cameras = self.cameras.iter().cloned().enumerate();
        Some(TipLook {
            reference: reference.collect::<Option<_>>()?,
            joints: self.present().ok()?,
            cameras: cameras.map(|(n, camera)| (camera, seeing(&n))).collect(),
            first: self.watch.first_pictures(),
            tips,
            network: self.following.network().map(|model| Network {
                model,
                too_slow: self.slow_network.clone(),
            }),
            model,
        })
    }

    /// Asks the planner for a correcting move, or keeps the pose, from what was seen.
    fn decide(&mut self, seen: &[Option<Sighted>]) {
        let around = self.knowledge.surroundings();
        let (Ok(present), Some(model)) = (self.present(), &self.knowledge.model) else {
            return self.stay(None);
        };
        let Some(correction) = &mut self.correction else {
            return;
        };
        let next = correction.correcting.next(model, &around, &present, seen);
        if may_have_lost_steps(&next, &self.motors) {
            // The next moves would begin from a wrong place too.
            self.halt();
            self.notice = Some(LOST_STEPS.into());
            return;
        }
        match next {
            Next::Keep(words) => self.stay(words),
            Next::Move(goal) => {
                // Through the planner, like every other move.
                let wanted: Vec<_> = goal.iter().copied().enumerate().collect();
                let at = |motor: &MotorAddress| measured_at(model, &self.measured, motor);
                let motors = MotorDrives::of(model).motor_goals(&wanted, &present, at);
                let action = Action::Pose {
                    motors: motors.into_iter().map(|(m, p)| (m.0, p)).collect(),
                };
                let sequence = Sequence {
                    name: String::new(),
                    model: fingerprint(model),
                    steps: vec![Step {
                        name: String::new(),
                        action,
                    }],
                };
                self.planner.ask(Job {
                    purpose: Purpose::Correct,
                    sequence,
                    model: model.clone(),
                    surroundings: around,
                    present,
                });
                self.set_stage(Stage::Planning);
            }
        }
    }

    /// The planner's answer for a correction.
    pub(super) fn correct(&mut self, legs: Option<Vec<sequence::Leg>>) {
        let Some(correction) = &self.correction else {
            return;
        };
        let aim = correction.aim.clone();
        match legs {
            Some(legs) if !legs.is_empty() => {
                self.mover.correct(legs, aim);
                self.set_stage(Stage::Moving);
            }
            _ => self.stay(Some(NO_HELP)),
        }
    }
}
