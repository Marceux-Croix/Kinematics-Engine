//! Corrections of the counts of motors that only count their steps.
//!
//! Such a motor is somewhere else than its count says after it lost steps or its power. The main
//! program can find the difference in the pictures. It is kept here, on the side of the main
//! program, so that every position in the program is a true one again and a saved model or
//! sequence still fits. The safety process knows nothing of it: it works with the counts of the
//! motors, and its limits hold for them. Without a correction nothing changes.

use device::{MotorId, MotorInfo, MotorState};
use std::collections::HashMap;

/// How far the count of each motor is ahead of its place, in radians.
#[derive(Debug, Default)]
pub(crate) struct Counts {
    ahead: HashMap<MotorId, f64>,
}

impl Counts {
    fn ahead(&self, id: &MotorId) -> f64 {
        self.ahead.get(id).copied().unwrap_or(0.0)
    }

    /// Makes the place of this motor larger by `by`, while its count stays as it is.
    pub fn correct(&mut self, id: &MotorId, by: f64) {
        *self.ahead.entry(id.clone()).or_default() -= by;
    }

    /// The count for a place.
    pub fn count(&self, id: &MotorId, place: f64) -> f64 {
        place + self.ahead(id)
    }

    /// The reading with the place in it.
    pub fn placed(&self, mut state: MotorState) -> MotorState {
        let ahead = self.ahead(&state.id);
        state.position = state.position.map(|count| count - ahead);
        state
    }

    /// The facts with the range of the places. The motor itself keeps the range of its counts.
    pub fn ranged(&self, mut info: MotorInfo) -> MotorInfo {
        let ahead = self.ahead(&info.id);
        info.range = info.range.map(|end| end - ahead);
        info
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    fn state(id: &str, position: f64) -> MotorState {
        MotorState {
            id: MotorId(id.into()),
            time: Duration::ZERO,
            position: Some(position),
            velocity: None,
            load: None,
            temperature_celsius: None,
            power_watts: None,
        }
    }

    #[test]
    fn a_corrected_place_and_its_goal_agree_and_other_motors_stay() {
        let mut counts = Counts::default();
        let (one, two) = (MotorId("1".into()), MotorId("2".into()));
        // The motor stands 0.1 below its count.
        counts.correct(&one, -0.1);
        assert_eq!(counts.placed(state("1", 0.5)).position, Some(0.4));
        assert_eq!(counts.count(&one, 0.4), 0.5);
        assert_eq!(counts.placed(state("2", 0.5)).position, Some(0.5));
        assert_eq!(counts.count(&two, 0.4), 0.4);
        counts.correct(&one, 0.1);
        assert_eq!(counts.count(&one, 0.4), 0.4);
    }
}
