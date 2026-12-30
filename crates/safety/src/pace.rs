//! Calculates how fast a motor turns from its measured positions, for a motor that reports no speed.

use std::{collections::VecDeque, time::Duration};

/// Time over which `Pace::speed` looks. One step of a position sensor must not look like motion.
const WINDOW: Duration = Duration::from_millis(100);
/// Shortest time between two readings that `Pace::latest` divides by. A shorter one would turn one
/// step of a position sensor into a high speed.
const SHORTEST: Duration = Duration::from_millis(10);

/// The last positions of one motor.
#[derive(Default)]
pub(crate) struct Pace {
    /// Time and position (radians) of each reading, oldest first. The times all differ.
    readings: VecDeque<(Duration, f64)>,
}

impl Pace {
    /// Takes the position (radians) that the motor measured at `time`, on the clock of the motor. A
    /// position that is not a finite number is left out.
    pub fn add(&mut self, time: Duration, position: f64) {
        if !position.is_finite() {
            return;
        }
        match self.readings.back() {
            // The clock started again, so the old times mean nothing.
            Some((last, _)) if time < *last => self.readings.clear(),
            // A motor that is slower than the control cycle gives the same reading again.
            Some((last, _)) if time == *last => {
                self.readings.pop_back();
            }
            _ => {}
        }
        self.readings.push_back((time, position));
        // Two readings always stay, for a motor that is read less often than the window.
        while self.readings.len() > 2 && self.readings[1].0 + WINDOW <= time {
            self.readings.pop_front();
        }
    }

    /// Returns the speed over about the last 100 ms in radians per second, without a sign. It comes
    /// from the distance between the outermost positions, so a motor that turns back does not seem
    /// to stand still. `None` before the second reading.
    pub fn speed(&self) -> Option<f64> {
        let (first, last) = self.ends()?;
        let positions = self.readings.iter().map(|(_, position)| *position);
        let low = positions.clone().fold(f64::INFINITY, f64::min);
        let high = positions.fold(f64::NEG_INFINITY, f64::max);
        Some((high - low) / (last.0 - first.0).max(WINDOW).as_secs_f64())
    }

    /// Returns the speed between the last two readings in radians per second, without a sign. It
    /// follows a change sooner than `speed`, and is less exact. `None` before the second reading.
    pub fn latest(&self) -> Option<f64> {
        let (_, last) = self.ends()?;
        let before = self.readings[self.readings.len() - 2];
        let time = (last.0 - before.0).max(SHORTEST);
        Some((last.1 - before.1).abs() / time.as_secs_f64())
    }

    /// Returns the oldest and the newest reading, or `None` when there are not two.
    fn ends(&self) -> Option<((Duration, f64), (Duration, f64))> {
        let two = self.readings.len() >= 2;
        two.then(|| (self.readings[0], self.readings[self.readings.len() - 1]))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Readings 20 ms apart.
    fn pace(positions: impl IntoIterator<Item = f64>) -> Pace {
        let mut pace = Pace::default();
        for (cycle, position) in (0..).zip(positions) {
            pace.add(Duration::from_millis(20 * cycle), position);
        }
        pace
    }

    fn is(speed: Option<f64>, wanted: f64) -> bool {
        speed.is_some_and(|speed| (speed - wanted).abs() < 1e-9)
    }

    #[test]
    fn steady_motion_gives_its_speed_in_both_directions() {
        assert_eq!(pace([0.3]).speed(), None);
        for way in [0.01, -0.01] {
            let pace = pace((0..20).map(|cycle| way * f64::from(cycle)));
            assert!(is(pace.speed(), 0.5) && is(pace.latest(), 0.5));
        }
    }

    #[test]
    fn a_motor_that_turns_back_does_not_stand_still() {
        let pace = pace([0.0, 0.01, 0.02, 0.03, 0.02, 0.01, 0.0]);
        assert!(pace.speed().unwrap() > 0.2);
    }

    #[test]
    fn one_step_of_the_sensor_is_not_motion() {
        let step = std::f64::consts::TAU / 4096.0;
        let pace = pace((0..20).map(|cycle| step * f64::from(cycle % 2)));
        assert!(pace.speed().unwrap() < 0.02);
    }

    #[test]
    fn a_motor_that_is_read_seldom_still_has_a_speed() {
        let mut pace = Pace::default();
        for cycle in 0..60 {
            // A new reading every 200 ms, at 0.5 radians per second.
            let time = f64::from(cycle / 10) * 0.2;
            pace.add(Duration::from_secs_f64(time), 0.5 * time);
        }
        assert!(is(pace.speed(), 0.5) && is(pace.latest(), 0.5));
    }

    #[test]
    fn a_bad_position_and_a_clock_that_starts_again_do_no_harm() {
        let mut pace = pace([0.0, 0.0, 0.0]);
        pace.add(Duration::from_secs(1), f64::NAN);
        assert!(is(pace.speed(), 0.0));
        pace.add(Duration::ZERO, 2.0);
        assert_eq!(pace.speed(), None);
    }
}
