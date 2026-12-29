//! Plans every step of a sequence before the arm moves.

use crate::{Action, Sequence, TipTarget, fingerprint};
use mechanism::{JointId, Mechanism, MotorAddress, MotorDrives, passive_joints, solve_passive};
use motion::{
    ContactChecker, NoPath, Pace, Trajectory, find_path, find_tip, find_tips, tip_goal, tip_goals,
};
use nalgebra::Point3;
use std::time::Duration;
use thiserror::Error;

/// The arm and what is around it.
pub struct Stage<'a> {
    pub model: &'a Mechanism,
    pub checker: &'a ContactChecker<'a>,
    pub pace: Pace,
}

/// One part of the plan, with the number of the step that it belongs to.
#[derive(Clone, Debug)]
pub struct Leg {
    pub step: usize,
    pub action: Move,
    /// The places that the tips must have when this leg ends, for a step that names
    /// them. The arm may look there and correct what is left.
    pub aim: Vec<TipTarget>,
}

#[derive(Clone, Debug)]
pub enum Move {
    Follow(Trajectory),
    /// Moves one joint until it arrives or something is held.
    Grip {
        joint: usize,
        position: f64,
    },
    Wait(Duration),
}

/// A step that the arm cannot do.
#[derive(Clone, Debug, Error, PartialEq)]
#[error("step {} ({name}) is not possible: {reason}", .step + 1)]
pub struct Problem {
    pub step: usize,
    pub name: String,
    pub reason: String,
}

/// A sequence may not grow beyond this many steps by repeating.
const MOST_STEPS: usize = 5000;

/// Plans the whole sequence from the joint positions `start`.
pub fn plan(sequence: &Sequence, stage: &Stage, start: &[f64]) -> Result<Vec<Leg>, Problem> {
    let mut order = vec![];
    for step in 0..sequence.steps.len() {
        if let Err(reason) = unroll(sequence, step, &mut order) {
            return Err(problem(sequence, step, reason));
        }
    }
    let same_model = sequence.model == fingerprint(stage.model);
    let mut present = start.to_vec();
    let mut legs = vec![];
    for step in order {
        let action = &sequence.steps[step].action;
        let moves = stage
            .carry_out(action, &mut present, same_model)
            .map_err(|reason| problem(sequence, step, reason))?;
        let aim = aim_of(stage.model, action);
        let made = moves.into_iter().map(|action| Leg {
            step,
            action,
            aim: vec![],
        });
        legs.extend(made);
        if let Some(last) = legs.last_mut() {
            last.aim = aim;
        }
    }
    Ok(legs)
}

fn problem(sequence: &Sequence, step: usize, reason: String) -> Problem {
    Problem {
        step,
        name: sequence.steps[step].name.clone(),
        reason,
    }
}

/// The tips that a step names, with their places.
fn aim_of(model: &Mechanism, action: &Action) -> Vec<TipTarget> {
    match action {
        Action::Tip { place } => {
            let usual = find_tip(model);
            let tip = find_tips(model).iter().position(|t| Some(*t) == usual);
            vec![TipTarget {
                tip: tip.unwrap_or_default(),
                place: *place,
            }]
        }
        Action::Tips { targets } => targets.clone(),
        _ => vec![],
    }
}

/// Adds a step to the order, and the steps that it repeats.
fn unroll(sequence: &Sequence, step: usize, order: &mut Vec<usize>) -> Result<(), String> {
    if order.len() >= MOST_STEPS {
        return Err("the sequence repeats too often".into());
    }
    let Action::Repeat { last, times } = sequence.steps[step].action else {
        order.push(step);
        return Ok(());
    };
    if last == 0 || last > step {
        return Err(format!("there are only {step} steps before it to repeat"));
    }
    for _ in 0..times {
        for earlier in step - last..step {
            unroll(sequence, earlier, order)?;
        }
    }
    Ok(())
}

impl Stage<'_> {
    /// The moves of one step. `present` becomes the pose at its end.
    fn carry_out(
        &self,
        action: &Action,
        present: &mut Vec<f64>,
        same_model: bool,
    ) -> Result<Vec<Move>, String> {
        match action {
            Action::Pose { motors } => {
                let goal = self.joints_at(|motor| motors.get(&motor.0).copied(), present)?;
                Ok(vec![self.go(present, goal)?])
            }
            Action::Tip { .. } | Action::Tips { .. } if !same_model => {
                Err("the machine was learned again since; save this step again".into())
            }
            Action::Tip { place } => {
                let goal = tip_goal(self.model, self.checker, &Point3::from(*place), present)
                    .map_err(|error| error.to_string())?;
                Ok(vec![self.go(present, goal)?])
            }
            Action::Tips { targets } => {
                let targets: Vec<_> = targets
                    .iter()
                    .map(|target| (target.tip, Point3::from(target.place)))
                    .collect();
                let goal = tip_goals(self.model, self.checker, &targets, present)
                    .map_err(|error| error.to_string())?;
                Ok(vec![self.go(present, goal)?])
            }
            Action::Path {
                motors,
                points,
                seconds,
            } => {
                let poses = points
                    .iter()
                    .map(|point| {
                        let position = |motor: &MotorAddress| {
                            let index = motors.iter().position(|name| *name == motor.0)?;
                            point.get(index).copied()
                        };
                        let pose = self.joints_at(position, present)?;
                        Ok::<_, String>(MotorDrives::of(self.model).possible(present, &pose))
                    })
                    .collect::<Result<Vec<_>, _>>()?;
                let first = poses.first().ok_or("it has no path")?.clone();
                let approach = self.go(present, first)?;
                let drives = MotorDrives::of(self.model);
                let shown = Trajectory::along_motors(&poses, *seconds, &self.pace, &drives);
                if !shown
                    .samples(400)
                    .iter()
                    .all(|pose| self.checker.is_free(pose))
                {
                    return Err("the machine would touch something on the way".into());
                }
                present.clone_from(&poses[poses.len() - 1]);
                Ok(vec![approach, Move::Follow(shown)])
            }
            Action::Gripper { open } => {
                let gripper = self.model.gripper.as_ref();
                let gripper = gripper.ok_or("no joint is marked as the gripper")?;
                let position = if *open { gripper.open } else { gripper.closed };
                let joint = gripper.joint.0;
                *present = MotorDrives::of(self.model).reach(present, &[(joint, position)]);
                present[joint] = position;
                Ok(vec![Move::Grip { joint, position }])
            }
            Action::Wait { seconds } => Duration::try_from_secs_f64(*seconds)
                .map(|time| vec![Move::Wait(time)])
                .map_err(|_| "the time to wait is not valid".into()),
            Action::Repeat { .. } => Ok(vec![]),
        }
    }

    /// Joint positions from motor positions. A motor that is not named stays.
    fn joints_at(
        &self,
        motor: impl Fn(&MotorAddress) -> Option<f64>,
        present: &[f64],
    ) -> Result<Vec<f64>, String> {
        let passive = passive_joints(self.model);
        let per_joint = MotorDrives::of(self.model).per_joint();
        let all = present.iter().enumerate();
        let joints: Result<Vec<f64>, String> = all
            .map(|(index, here)| {
                // Passive joints are solved from the others afterward.
                if passive.contains(&index) {
                    return Ok(*here);
                }
                let position = self.model.actuation.joint_position(JointId(index), &motor);
                let position = position.unwrap_or(*here);
                let [low, high] = self.model.joints[index].range.value;
                // Readings scatter a little, also at the end of the range.
                const SCATTER: f64 = 0.03;
                let scatter = SCATTER / per_joint[index];
                if position < low - scatter || position > high + scatter {
                    let name = &self.model.joints[index].name;
                    return Err(format!("{name} cannot turn that far"));
                }
                Ok(position.clamp(low, high))
            })
            .collect();
        Ok(solve_passive(self.model, &joints?))
    }

    fn go(&self, present: &mut Vec<f64>, goal: Vec<f64>) -> Result<Move, String> {
        let drives = MotorDrives::of(self.model);
        let goal = solve_passive(self.model, &drives.possible(present, &goal));
        let ranges: Vec<_> = self.model.joints.iter().map(|j| j.range.value).collect();
        let path = find_path(self.checker, &ranges, present, &goal)
            .map_err(|error: NoPath| error.to_string())?;
        *present = goal;
        Ok(Move::Follow(Trajectory::of_motors(
            &path, &self.pace, &drives,
        )))
    }
}
