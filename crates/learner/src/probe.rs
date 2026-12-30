//! Finds how far each joint can turn. A joint creeps outward with little torque
//! until something holds it. One firmer push follows, because a sticky spot gives
//! way and an end of travel does not. Then it backs off and tries again with the
//! rest of the arm in another pose. A true end is at the same place both times.

use crate::look::LearnError;
use device::{MotorBus, MotorId, MotorInfo};
use std::time::Duration;

/// How the search for the ends of a joint moves and pushes.
pub struct ProbePlan {
    /// Radians per second.
    pub speed: f64,
    /// Fraction of rated torque. It has to turn the joint, but not strain it.
    pub torque: f64,
    /// Fraction of rated torque for the firmer push. It stays below the load at
    /// which the safety process stops the arm.
    pub firm_torque: f64,
    /// Kept free before a found end, in radians.
    pub margin: f64,
    /// Turn of the neighboring joints for the second look, in radians.
    pub other_pose: f64,
    /// Longest search in one direction, in radians.
    pub farthest: f64,
}

impl Default for ProbePlan {
    fn default() -> Self {
        Self {
            speed: 0.5,
            torque: 0.35,
            firm_torque: 0.6,
            margin: 0.035,
            other_pose: 0.3,
            farthest: 3.0,
        }
    }
}

/// One end of the travel of a motor, as a motor position in radians.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum End {
    /// The joint cannot turn farther. The margin is already taken off.
    Found(f64),
    /// Not a proven end, only the farthest place that is safe to use, and why.
    NotFound(f64, Open),
}

/// Why an end was not found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Open {
    /// The joint turned as far as the search goes.
    TurnsFar,
    /// Something is there before the end, or the machine would touch itself.
    InTheWay,
    /// The motor cannot tell what holds it.
    NoLoad,
}

impl End {
    /// The motor position of this end, proven or not.
    pub fn position(&self) -> f64 {
        match self {
            Self::Found(position) | Self::NotFound(position, _) => *position,
        }
    }
}

const CYCLE: Duration = Duration::from_millis(20);
/// The goal runs this far ahead of the joint, in radians. The safety process
/// takes a larger distance for a blocked motor.
const LEAD: f64 = 0.04;
/// Cycles without progress that count as held.
const HELD_CYCLES: usize = 15;
/// The least advance, in radians, that counts as progress.
const PROGRESS: f64 = 0.002;
/// The second look at an end begins this far before it, in radians.
const RUN_UP: f64 = 0.25;
/// Two looks at the same end agree within this many radians.
const SAME_PLACE: f64 = 0.03;

/// Searches the ends of the motors' travel. Moves motors.
pub struct Prober<'a> {
    /// The motors.
    pub bus: &'a mut dyn MotorBus,
    /// Lets time pass.
    pub wait: &'a mut dyn FnMut(Duration),
    /// Whether a pose is free of contact, from motor positions. Probing never
    /// enters a pose for which this says no.
    pub is_free: &'a dyn Fn(&[f64]) -> bool,
    /// The speeds, torques and distances of the search.
    pub plan: ProbePlan,
}

impl Prober<'_> {
    /// The two ends of each motor, low and high. The arm returns to `start`.
    /// A motor without load feedback keeps the range that was visited.
    pub fn probe_all(
        &mut self,
        motors: &[MotorInfo],
        start: &[f64],
        visited: &[[f64; 2]],
    ) -> Result<Vec<[End; 2]>, LearnError> {
        (0..motors.len())
            .map(|index| self.probe_motor(motors, index, start, visited[index]))
            .collect()
    }

    /// The two ends of one motor.
    pub fn probe_motor(
        &mut self,
        motors: &[MotorInfo],
        index: usize,
        start: &[f64],
        visited: [f64; 2],
    ) -> Result<[End; 2], LearnError> {
        if !motors[index].reports_load {
            return Ok(visited.map(|position| End::NotFound(position, Open::NoLoad)));
        }
        let low = self.probe_end(motors, index, start, -1.0)?;
        let high = self.probe_end(motors, index, start, 1.0)?;
        Ok([low, high])
    }

    /// Finds the end in one direction (`sign` is -1 or 1) by two looks, the second with the
    /// neighbor motors elsewhere. The arm returns to `start`.
    fn probe_end(
        &mut self,
        motors: &[MotorInfo],
        index: usize,
        start: &[f64],
        sign: f64,
    ) -> Result<End, LearnError> {
        let margin = self.plan.margin;
        let inside = |position: f64| position - sign * margin;
        let first = self.creep(motors, index, start, sign)?;
        let mut other = start.to_vec();
        for neighbor in [index.wrapping_sub(1), index + 1] {
            if let Some(position) = other.get_mut(neighbor) {
                *position -= position.signum() * self.plan.other_pose;
            }
        }
        if !(self.is_free)(&other) {
            other = start.to_vec();
        }
        // The second look starts a little before the first halt, to save time.
        let mut near = other.clone();
        near[index] = first.position() - sign * RUN_UP;
        if sign * (near[index] - start[index]) > 0.0 && self.is_way_free(start, &near) {
            other = near;
        }
        let second = self.creep(motors, index, &other, sign)?;
        self.go(motors, start)?;
        Ok(match (first, second) {
            (Halt::Held(a), Halt::Held(b)) if (a - b).abs() < SAME_PLACE => {
                End::Found(inside(sign * (sign * a).min(sign * b)))
            }
            // The joint went farther once, so the nearer halt was not the end.
            (a, b) => {
                let nearer = sign * (sign * a.position()).min(sign * b.position());
                let why = if a.is_far() && b.is_far() {
                    Open::TurnsFar
                } else {
                    Open::InTheWay
                };
                End::NotFound(inside(nearer), why)
            }
        })
    }

    /// Whether all poses on the straight way from `from` to `to` are free of contact.
    fn is_way_free(&self, from: &[f64], to: &[f64]) -> bool {
        const LOOKS: usize = 40;
        (0..=LOOKS).all(|look| {
            let part = look as f64 / LOOKS as f64;
            let pairs = from.iter().zip(to);
            let pose: Vec<f64> = pairs.map(|(a, b)| a + (b - a) * part).collect();
            (self.is_free)(&pose)
        })
    }

    /// Moves one joint outward from `pose` until something holds it.
    fn creep(
        &mut self,
        motors: &[MotorInfo],
        index: usize,
        pose: &[f64],
        sign: f64,
    ) -> Result<Halt, LearnError> {
        self.go(motors, pose)?;
        let motor = &motors[index];
        let id = &motor.id;
        self.bus.set_caps(id, self.plan.speed, self.plan.torque)?;
        let mut farthest = self.position(id)?;
        let last = pose[index] + sign * self.plan.farthest;
        let mut without_progress = 0;
        let mut firm = false;
        let halt = loop {
            let here = self.position(id)?;
            let goal = here + sign * LEAD;
            let mut next = pose.to_vec();
            next[index] = goal;
            let outside = goal < motor.range[0] || goal > motor.range[1];
            if outside || sign * (goal - last) > 0.0 {
                break Halt::Far(here);
            }
            if !(self.is_free)(&next) {
                break Halt::Forbidden(here);
            }
            self.bus.set_goal(id, goal)?;
            (self.wait)(CYCLE);
            if sign * (here - farthest) > PROGRESS {
                farthest = here;
                without_progress = 0;
                if firm {
                    firm = false;
                    self.bus.set_caps(id, self.plan.speed, self.plan.torque)?;
                }
            } else {
                without_progress += 1;
            }
            if without_progress > HELD_CYCLES {
                if firm {
                    break Halt::Held(here);
                }
                firm = true;
                without_progress = 0;
                self.bus
                    .set_caps(id, self.plan.speed, self.plan.firm_torque)?;
            }
        };
        // Off the end at once, so that nothing keeps pushing.
        self.bus.set_goal(id, halt.position() - sign * LEAD)?;
        for _ in 0..HELD_CYCLES {
            (self.wait)(CYCLE);
        }
        self.bus.set_caps(id, motor.max_speed, 1.0)?;
        Ok(halt)
    }

    /// Moves to a pose in steps that stay close to the straight line.
    fn go(&mut self, motors: &[MotorInfo], pose: &[f64]) -> Result<(), LearnError> {
        const LONGEST: usize = 1500;
        for _ in 0..LONGEST {
            let mut arrived = true;
            for (motor, goal) in motors.iter().zip(pose) {
                let here = self.position(&motor.id)?;
                arrived &= (here - goal).abs() < 0.01;
                self.bus.set_goal(&motor.id, *goal)?;
            }
            if arrived {
                return Ok(());
            }
            (self.wait)(CYCLE);
        }
        Err(LearnError::Held)
    }

    /// The present position of one motor.
    fn position(&mut self, id: &MotorId) -> Result<f64, LearnError> {
        let state = self.bus.read(id)?;
        let lost = || device::DeviceError::Lost(format!("motor {id} gives no position"));
        Ok(state.position.ok_or_else(lost)?)
    }
}

/// Why and where a creeping joint stopped.
#[derive(Clone, Copy)]
enum Halt {
    /// Something holds the joint.
    Held(f64),
    /// The arm would touch itself.
    Forbidden(f64),
    /// The search or the motor's own range ends here.
    Far(f64),
}

impl Halt {
    /// The motor position where the joint stopped.
    fn position(&self) -> f64 {
        match self {
            Self::Held(position) | Self::Forbidden(position) | Self::Far(position) => *position,
        }
    }

    /// Whether the search or the motor's range ended, with nothing met.
    fn is_far(&self) -> bool {
        matches!(self, Self::Far(_))
    }
}
