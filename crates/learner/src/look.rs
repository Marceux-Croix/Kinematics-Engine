//! Moves to a pose, waits until the arm is still, and takes pictures.

use device::{Camera, DeviceError, MotorBus, MotorId};
use std::time::Duration;
use thiserror::Error;
use vision::{Gray, average};

#[derive(Debug, Error, PartialEq)]
pub enum LearnError {
    #[error(transparent)]
    Device(#[from] DeviceError),
    #[error("no motor that reports its position was found")]
    NoMotors,
    #[error("motor {0} did not come to rest")]
    NotStill(MotorId),
}

pub struct Eyes<'a> {
    pub bus: &'a mut dyn MotorBus,
    pub cameras: &'a mut [Box<dyn Camera>],
    /// Lets time pass. A simulated arm advances its own clock here.
    pub wait: &'a mut dyn FnMut(Duration),
    pub motors: Vec<MotorId>,
    /// Pictures averaged for each look.
    pub pictures: usize,
}

const CYCLE: Duration = Duration::from_millis(20);
const LONGEST_MOVE: usize = 500;
/// Readings this close together for `STILL_CYCLES` in a row mean "still".
const STILL: f64 = 2e-4;
const STILL_CYCLES: usize = 8;

impl Eyes<'_> {
    pub fn move_to(&mut self, goals: &[f64]) -> Result<(), LearnError> {
        for (motor, goal) in self.motors.iter().zip(goals) {
            self.bus.set_goal(motor, *goal)?;
        }
        let mut before = self.positions()?;
        let mut calm = 0;
        for _ in 0..LONGEST_MOVE {
            (self.wait)(CYCLE);
            let now = self.positions()?;
            let restless = before
                .iter()
                .zip(&now)
                .position(|(a, b)| (a - b).abs() > STILL);
            calm = if restless.is_some() { 0 } else { calm + 1 };
            if calm == STILL_CYCLES {
                return Ok(());
            }
            before = now;
        }
        Err(LearnError::NotStill(self.motors[0].clone()))
    }

    pub fn positions(&mut self) -> Result<Vec<f64>, LearnError> {
        let read = |motor| -> Result<f64, LearnError> {
            let state = self.bus.read(motor)?;
            state
                .position
                .ok_or_else(|| DeviceError::Lost(format!("motor {motor} gives no position")).into())
        };
        self.motors.iter().map(read).collect()
    }

    /// One picture per camera, each the average of several.
    pub fn look(&mut self) -> Result<Vec<Gray>, LearnError> {
        let mut views = vec![];
        for camera in self.cameras.iter_mut() {
            let mut frames = vec![];
            for _ in 0..self.pictures {
                (self.wait)(Duration::from_millis(33));
                frames.push(camera.capture()?);
            }
            views.push(average(&frames));
        }
        Ok(views)
    }
}
