//! Moves the machine freely, and stops it when something holds a motor.

use crate::{
    TouchError,
    feel::Sample,
    machine::Machine,
    motors::{CYCLE, Motors},
};
use motion::{Pace, Trajectory};
use std::collections::VecDeque;

/// A motor is held when it is this far (radians) from its goal and has moved less than `MOVED` in
/// the last `PATIENCE` cycles. The safety process allows a larger distance, so this stops first.
const FAR: f64 = 0.03;
const MOVED: f64 = 0.002;
const PATIENCE: usize = 8;
/// Cycles to come to rest at the end of a way.
const REST: usize = 15;

/// Remembers the last positions of the motors.
#[derive(Default)]
pub(crate) struct Watch {
    last: VecDeque<Vec<f64>>,
}

impl Watch {
    /// Takes a sample and returns the number of a motor that something holds.
    pub fn held(&mut self, sample: &Sample) -> Option<usize> {
        self.last.push_back(sample.positions.clone());
        if self.last.len() <= PATIENCE {
            return None;
        }
        let before = self.last.pop_front()?;
        (0..before.len()).find(|&motor| {
            let here = sample.positions[motor];
            (sample.goals[motor] - here).abs() > FAR && (here - before[motor]).abs() < MOVED
        })
    }
}

/// Moves along straight lines between joint positions, no motor faster than `speed`. When something
/// holds a motor, all motors stop where they are.
pub(crate) fn travel(
    motors: &mut Motors,
    machine: &Machine,
    path: &[Vec<f64>],
    speed: f64,
) -> Result<(), TouchError> {
    let usual = Pace::default();
    let pace = Pace {
        speed: speed.min(usual.speed),
        ..usual
    };
    let way = Trajectory::of_motors(path, &pace, &machine.drives);
    let cycles = way.duration().div_duration_f64(CYCLE).ceil() as u32;
    let mut watch = Watch::default();
    for cycle in (1..=cycles).chain(std::iter::repeat_n(cycles, REST)) {
        let sample = motors.follow(machine.motors(&way.at(CYCLE * cycle)))?;
        if let Some(motor) = watch.held(&sample) {
            motors.stop()?;
            return Err(TouchError::Bumped(motors.id(motor).to_string()));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn held_at(samples: impl Iterator<Item = (f64, f64)>) -> Option<usize> {
        let mut watch = Watch::default();
        let samples = samples.map(|(position, goal)| Sample {
            positions: vec![position],
            goals: vec![goal],
            loads: vec![],
        });
        samples
            .enumerate()
            .find_map(|(cycle, sample)| watch.held(&sample).map(|_| cycle))
    }

    #[test]
    fn only_a_motor_that_stands_still_far_from_its_goal_is_held() {
        assert_eq!(held_at((0..50).map(|_| (0.0, 0.02))), None);
        assert_eq!(held_at((0..50).map(|n| (0.001 * f64::from(n), 0.1))), None);
        assert_eq!(held_at((0..50).map(|_| (0.0, 0.05))), Some(PATIENCE));
    }
}
