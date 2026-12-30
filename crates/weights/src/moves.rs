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
/// A motor has arrived when it is this near its goal, in radians. A motor under load can
/// stop a little short.
const NEAR: f64 = 0.02;
/// Time that a motor gets after it arrived, to come to rest.
const REST: Duration = Duration::from_millis(600);
/// Points of a path that are checked.
const CHECKS: usize = 20;

pub(crate) struct Mover<'a> {
    pub bus: &'a mut dyn MotorBus,
    pub wait: &'a mut dyn FnMut(Duration),
    pub ids: Vec<MotorId>,
    pub limits: Limits,
    pub kinematics: Kinematics,
    pub allowed: &'a dyn Fn(&[f64]) -> bool,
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
        self.send(motor, goal, self.limits.speed)?;
        self.arrive(&[(motor, goal)], (goal - start).abs() / self.limits.speed)?;
        Ok(())
    }

    /// Waits until each motor is at its goal and then at rest. `expected` is the time that
    /// the longest way takes, in seconds.
    fn arrive(&mut self, goals: &[(usize, f64)], expected: f64) -> Result<(), Error> {
        let steps = ((2.0 * expected + 3.0) / STEP.as_secs_f64()) as usize;
        for &(motor, goal) in goals {
            let mut left = steps;
            while (self.position(motor)? - goal).abs() >= NEAR {
                if left == 0 {
                    return Err(Error::Stalled(self.ids[motor].0.clone()));
                }
                left -= 1;
                self.pause(STEP);
            }
        }
        for _ in 0..REST.as_millis() / STEP.as_millis() {
            self.pause(STEP);
            // A reading keeps a device that must be asked in step.
            self.position(goals[0].0)?;
        }
        Ok(())
    }

    /// Whether every point on the straight way between two sets of motor positions is
    /// allowed.
    fn clear(&self, from: &[f64], to: &[f64]) -> bool {
        (1..=CHECKS).all(|i| {
            let share = i as f64 / CHECKS as f64;
            let at: Vec<f64> = from
                .iter()
                .zip(to)
                .map(|(a, b)| a + share * (b - a))
                .collect();
            (self.allowed)(&self.kinematics.joints(&at))
        })
    }

    /// Brings all motors to `goal` together, straight or by way of `home`. Returns `false`,
    /// without a move, when neither way is allowed.
    pub fn all(&mut self, goal: &[f64], home: &[f64]) -> Result<bool, Error> {
        let start = self.positions()?;
        if self.clear(&start, goal) {
            self.straight(&start, goal)?;
        } else if self.clear(&start, home) && self.clear(home, goal) {
            self.straight(&start, home)?;
            self.straight(home, goal)?;
        } else {
            return Ok(false);
        }
        Ok(true)
    }

    /// The motors run at speeds in proportion to their ways, so that they arrive together.
    fn straight(&mut self, start: &[f64], goal: &[f64]) -> Result<(), Error> {
        let most = start
            .iter()
            .zip(goal)
            .fold(0.0_f64, |m, (a, b)| m.max((b - a).abs()));
        if most < NEAR {
            return Ok(());
        }
        for motor in 0..goal.len() {
            let way = (goal[motor] - start[motor]).abs();
            let speed = self.limits.speed * (way / most).max(0.02);
            self.send(motor, goal[motor], speed)?;
        }
        let goals: Vec<_> = goal.iter().copied().enumerate().collect();
        self.arrive(&goals, most / self.limits.speed)
    }
}
