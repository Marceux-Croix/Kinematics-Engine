//! Slow moves of the motors through the motor interface, inside the caps of the caller. The
//! torque is never switched.

use crate::{Error, plan::Kinematics};
use device::{MotorBus, MotorId, MotorState};
use std::time::Duration;

/// The most speed (radians per second) and torque (fraction of rated torque) that a
/// measurement may use.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Limits {
    pub speed: f64,
    pub torque: f64,
}

/// Time between two readings.
pub(crate) const STEP: Duration = Duration::from_millis(10);
/// The slowest speed of a motor that moves with others, in radians per second. A safety layer
/// can take a slower motor for a blocked one.
const SLOWEST: f64 = 0.05;
/// A motor has arrived when it is this near its goal, in radians. A motor under load can
/// stop a little short.
const NEAR: f64 = 0.02;
/// Time that a motor gets after it arrived, to come to rest.
const REST: Duration = Duration::from_millis(600);

/// Finds a way between two sets of joint positions: the poses to pass, with both ends, with a
/// free straight move from each one to the next. `None` when there is no free way.
pub type Route<'a> = dyn Fn(&[f64], &[f64]) -> Option<Vec<Vec<f64>>> + 'a;

pub(crate) struct Mover<'a> {
    pub bus: &'a mut dyn MotorBus,
    pub wait: &'a mut dyn FnMut(Duration),
    pub ids: Vec<MotorId>,
    pub limits: Limits,
    pub kinematics: Kinematics,
    pub route: &'a Route<'a>,
}

impl Mover<'_> {
    pub fn read(&mut self, motor: usize) -> Result<MotorState, Error> {
        Ok(self.bus.read(&self.ids[motor])?)
    }

    pub fn position(&mut self, motor: usize) -> Result<f64, Error> {
        let missing = || Error::Missing(self.ids[motor].0.clone(), "position");
        self.bus
            .read(&self.ids[motor])?
            .position
            .ok_or_else(missing)
    }

    pub fn positions(&mut self) -> Result<Vec<f64>, Error> {
        (0..self.ids.len()).map(|m| self.position(m)).collect()
    }

    pub fn pause(&mut self, time: Duration) {
        (self.wait)(time);
    }

    /// Sends one motor toward a goal at a speed inside the caps.
    pub fn send(&mut self, motor: usize, goal: f64, speed: f64) -> Result<(), Error> {
        let speed = speed.min(self.limits.speed);
        self.bus
            .set_caps(&self.ids[motor], speed, self.limits.torque)?;
        self.bus.set_goal(&self.ids[motor], goal)?;
        Ok(())
    }

    /// Moves one motor and waits until it is at rest.
    pub fn one(&mut self, motor: usize, goal: f64) -> Result<(), Error> {
        let start = self.position(motor)?;
        let speed = self.limits.speed;
        self.send(motor, goal, speed)?;
        self.arrive(&[(motor, goal, speed)], (goal - start).abs() / speed)?;
        Ok(())
    }

    /// Waits until each motor is at its goal and then at rest. `expected` is the time that
    /// the longest way takes, in seconds.
    ///
    /// A safety layer may cut a goal to a short step from where the motor is, so each goal is
    /// sent again until the motor is there.
    fn arrive(&mut self, goals: &[(usize, f64, f64)], expected: f64) -> Result<(), Error> {
        let steps = ((2.0 * expected + 3.0) / STEP.as_secs_f64()) as usize;
        let mut left = steps;
        loop {
            let mut late = None;
            for &(motor, goal, speed) in goals {
                if (self.position(motor)? - goal).abs() >= NEAR {
                    self.send(motor, goal, speed)?;
                    late = Some(motor);
                }
            }
            let Some(motor) = late else { break };
            if left == 0 {
                return Err(Error::Stalled(self.ids[motor].0.clone()));
            }
            left -= 1;
            self.pause(STEP);
        }
        for _ in 0..REST.as_millis() / STEP.as_millis() {
            self.pause(STEP);
            // A reading keeps a device that must be asked in step.
            self.position(goals[0].0)?;
        }
        Ok(())
    }

    /// Brings all motors to `goal` together, by the way that `route` gives, straight or by way
    /// of `home`. Returns `false`, without a move, when neither is possible.
    pub fn all(&mut self, goal: &[f64], home: &[f64]) -> Result<bool, Error> {
        let start = self.positions()?;
        let joints = |motors: &[f64]| self.kinematics.joints(motors);
        let way = |from: &[f64], to: &[f64]| (self.route)(&joints(from), &joints(to));
        let legs = match way(&start, goal) {
            Some(poses) => vec![(poses, goal)],
            None => match (way(&start, home), way(home, goal)) {
                (Some(first), Some(second)) => vec![(first, home), (second, goal)],
                _ => return Ok(false),
            },
        };
        for (poses, end) in legs {
            // The first pose is where the motors are, and the last is given exactly.
            let count = poses.len().saturating_sub(2);
            for pose in poses.iter().skip(1).take(count) {
                let motors = self.kinematics.motors(pose);
                self.straight(&motors)?;
            }
            self.straight(end)?;
        }
        Ok(true)
    }

    /// The motors run at speeds in proportion to their ways, so that they arrive together.
    fn straight(&mut self, goal: &[f64]) -> Result<(), Error> {
        let start = self.positions()?;
        let most = start
            .iter()
            .zip(goal)
            .fold(0.0_f64, |m, (a, b)| m.max((b - a).abs()));
        if most < NEAR {
            return Ok(());
        }
        let mut goals = vec![];
        for motor in 0..goal.len() {
            let way = (goal[motor] - start[motor]).abs();
            let speed = (self.limits.speed * (way / most)).max(SLOWEST.min(self.limits.speed));
            self.send(motor, goal[motor], speed)?;
            goals.push((motor, goal[motor], speed));
        }
        self.arrive(&goals, most / self.limits.speed)
    }
}
