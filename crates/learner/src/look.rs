//! Moves to a pose, waits until the arm is still, and takes pictures.

use device::{Camera, DeviceError, Frame, MotorBus, MotorId};
use std::{panic::resume_unwind, thread, time::Duration};
use thiserror::Error;
use vision::{Gray, average};

/// Why the learning stopped.
#[derive(Debug, Error, PartialEq)]
pub enum LearnError {
    #[error(transparent)]
    Device(#[from] DeviceError),
    #[error("no motor that reports its position was found")]
    NoMotors,
    #[error("the machine has no motor {0} that reports its position")]
    NoSuchMotor(MotorId),
    #[error("these are not the motors of the earlier run; learn the machine again")]
    OtherMotors,
    #[error("the machine does not come back to where the earlier run began")]
    NotAtReference,
    #[error("motor {0} did not come to rest")]
    NotStill(MotorId),
    #[error("the machine was held for too long")]
    Held,
    #[error("a camera moves again and again; fix it in place")]
    CameraKeepsMoving,
    #[error("the camera's new place was not found; learn the machine again")]
    CameraLost,
    #[error(
        "motor {0} lost steps, and the pictures do not show where it stands now; free it, lower its speed or its load, and learn again"
    )]
    LostSteps(MotorId),
    #[error(
        "a motor of this machine only counts its steps, so nothing shows that it stands where the earlier run began; learn the machine again"
    )]
    OnlyCounted,
}

/// The motors and cameras, for moving to a pose and looking.
pub struct Eyes<'a> {
    pub bus: &'a mut dyn MotorBus,
    pub cameras: &'a mut [Box<dyn Camera>],
    /// Lets time pass. A simulated arm advances its own clock here.
    pub wait: &'a mut dyn FnMut(Duration),
    pub motors: Vec<MotorId>,
    /// How far each motor's count is ahead of its place, in radians. All goals and positions here are
    /// places. It is zero until a motor that only counts its steps loses some.
    pub shift: Vec<f64>,
    /// Pictures averaged for each look.
    pub pictures: usize,
}

const CYCLE: Duration = Duration::from_millis(20);
/// Most cycles to wait for the motors to come to rest.
const LONGEST_MOVE: usize = 500;
/// Readings this close together for `STILL_CYCLES` in a row mean "still".
const STILL: f64 = 2e-4;
const STILL_CYCLES: usize = 8;
/// Farther than this from its goal, a motor at rest is being held.
const ARRIVED: f64 = 0.03;
/// The arm may be held for two minutes, which is time for a person to look.
const HELD_PAUSE: Duration = Duration::from_millis(500);
const HELD_TRIES: usize = 170;

impl Eyes<'_> {
    /// Moves every motor and waits until the arm is still. When the arm was held
    /// on the way, for example by a safety stop, this waits until it may move
    /// again and then goes on.
    pub fn move_to(&mut self, goals: &[f64]) -> Result<(), LearnError> {
        for _ in 0..HELD_TRIES {
            if self.try_move_to(goals)? {
                return Ok(());
            }
            (self.wait)(HELD_PAUSE);
        }
        Err(LearnError::Held)
    }

    /// Waits until no motor moves, and returns the motor positions.
    fn wait_until_still(&mut self) -> Result<Vec<f64>, LearnError> {
        let mut before = self.positions()?;
        let mut calm = 0;
        let mut restless = 0;
        for _ in 0..LONGEST_MOVE {
            (self.wait)(CYCLE);
            let now = self.positions()?;
            let moved = before
                .iter()
                .zip(&now)
                .position(|(a, b)| (a - b).abs() > STILL);
            restless = moved.unwrap_or(restless);
            calm = if moved.is_some() { 0 } else { calm + 1 };
            if calm == STILL_CYCLES {
                return Ok(now);
            }
            before = now;
        }
        Err(LearnError::NotStill(self.motors[restless].clone()))
    }

    /// Moves every motor once and tells whether all of them arrived. A motor that something
    /// holds is not pushed again.
    pub fn try_move_to(&mut self, goals: &[f64]) -> Result<bool, LearnError> {
        for ((motor, goal), shift) in self.motors.iter().zip(goals).zip(&self.shift) {
            self.bus.set_goal(motor, *goal + shift)?;
        }
        let rest = self.wait_until_still()?;
        Ok(rest.iter().zip(goals).all(|(a, b)| (a - b).abs() < ARRIVED))
    }

    /// Arrives at a pose from below in every joint, so that loose gears always
    /// rest on the same side.
    pub fn move_from_below(&mut self, goals: &[f64], margin: f64) -> Result<(), LearnError> {
        if margin > 0.0 {
            let below: Vec<f64> = goals.iter().map(|goal| goal - margin).collect();
            self.move_to(&below)?;
        }
        self.move_to(goals)
    }

    /// The present position of each motor, in the order of `motors`.
    pub fn positions(&mut self) -> Result<Vec<f64>, LearnError> {
        let read = |(motor, shift): (&MotorId, &f64)| -> Result<f64, LearnError> {
            let state = self.bus.read(motor)?;
            let place = state.position.map(|position| position - shift);
            place
                .ok_or_else(|| DeviceError::Lost(format!("motor {motor} gives no position")).into())
        };
        self.motors.iter().zip(&self.shift).map(read).collect()
    }

    /// One picture per camera, each the average of several. All cameras look at the
    /// same time.
    pub fn look(&mut self) -> Result<Vec<Gray>, LearnError> {
        let mut frames = vec![vec![]; self.cameras.len()];
        for _ in 0..self.pictures {
            (self.wait)(Duration::from_millis(33));
            for (own, frame) in frames.iter_mut().zip(capture_all(self.cameras)) {
                own.push(frame?);
            }
        }
        Ok(frames.iter().map(|own| average(own)).collect())
    }
}

/// Takes one picture with each camera, all at once.
fn capture_all(cameras: &mut [Box<dyn Camera>]) -> Vec<Result<Frame, DeviceError>> {
    thread::scope(|scope| {
        let looks: Vec<_> = cameras
            .iter_mut()
            .map(|camera| scope.spawn(|| camera.capture()))
            .collect();
        let taken = looks.into_iter().map(|look| look.join());
        taken
            .map(|frame| frame.unwrap_or_else(|panic| resume_unwind(panic)))
            .collect()
    })
}
