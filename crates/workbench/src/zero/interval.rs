//! Decides when the machine has driven so much that lost steps must be looked for.

use std::time::{Duration, Instant};

/// So many moves are a normal piece of work. A later check would leave more of it wrong.
const MOVES: usize = 10;
/// The way of all counting motors together, in radians: two whole turns. Long moves lose steps
/// sooner than short ones.
const WAY: f64 = 4.0 * std::f64::consts::PI;
/// Less way than this (radians) is no move, only a correction or the last step of one.
const LEAST: f64 = 0.02;
/// A machine whose motors turn less than this together (radians) in one cycle stands still.
const STILL: f64 = 1e-4;

/// Counts the moves since the last check.
pub struct Interval {
    /// The last positions of the counting motors.
    last: Option<Vec<f64>>,
    /// The way of the present move, and of all moves before it.
    present: f64,
    before: f64,
    moves: usize,
    /// When the machine began to rest.
    resting: Option<Instant>,
    /// A long job ended, so the check is due at once.
    is_due: bool,
}

impl Default for Interval {
    fn default() -> Self {
        Self {
            last: None,
            present: 0.0,
            before: 0.0,
            moves: 0,
            resting: None,
            is_due: false,
        }
    }
}

impl Interval {
    /// Takes the present positions of the counting motors. `is_free` tells that no motion runs or is
    /// planned.
    pub fn follow(&mut self, positions: Vec<f64>, is_free: bool, now: Instant) {
        let pairs = self.last.iter().flatten().zip(&positions);
        let way: f64 = pairs.map(|(from, to)| (to - from).abs()).sum();
        self.last = Some(positions);
        self.present += way;
        if way > STILL || !is_free {
            self.resting = None;
            return;
        }
        if self.resting.is_none() {
            self.resting = Some(now);
            self.moves += usize::from(self.present > LEAST);
            self.before += std::mem::take(&mut self.present);
        }
    }

    /// Makes the check due at the next rest.
    pub fn hurry(&mut self) {
        self.is_due = true;
    }

    /// Whether a check is due and the machine has rested for this time.
    pub fn is_over(&self, rest: Duration, now: Instant) -> bool {
        let is_due = self.is_due || self.moves >= MOVES || self.before >= WAY;
        let rested = self.resting.is_some_and(|since| now - since >= rest);
        is_due && rested
    }

    /// Begins again, after a check or because the user stopped it.
    pub fn restart(&mut self) {
        *self = Self::default();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const REST: Duration = Duration::from_secs(5);

    /// Moves one motor there in a few cycles and rests for so many seconds.
    fn go(interval: &mut Interval, now: &mut Instant, from: f64, to: f64, seconds: u64) {
        for step in 0..=4 {
            let at = from + (to - from) * f64::from(step) / 4.0;
            interval.follow(vec![at], false, *now);
            *now += Duration::from_millis(20);
        }
        interval.follow(vec![to], true, *now);
        *now += Duration::from_secs(seconds);
        interval.follow(vec![to], true, *now);
    }

    #[test]
    fn many_moves_or_a_long_way_make_a_check_due_at_rest_only() {
        let mut now = Instant::now();
        let mut interval = Interval::default();
        for index in 0..MOVES {
            assert!(!interval.is_over(REST, now), "after {index} moves");
            let ends = if index % 2 == 0 {
                [0.0, 0.1]
            } else {
                [0.1, 0.0]
            };
            go(&mut interval, &mut now, ends[0], ends[1], 1);
        }
        assert!(
            !interval.is_over(REST, now),
            "it has not rested long enough"
        );
        now += REST;
        assert!(interval.is_over(REST, now));
        // A new motion ends the rest.
        interval.follow(vec![0.0], false, now);
        assert!(!interval.is_over(REST, now));
        interval.restart();
        go(&mut interval, &mut now, 0.0, WAY + 0.1, 6);
        assert!(interval.is_over(REST, now));
    }

    #[test]
    fn a_machine_that_rests_is_never_due_unless_a_job_asks_for_it() {
        let mut now = Instant::now();
        let mut interval = Interval::default();
        for _ in 0..100 {
            go(&mut interval, &mut now, 0.3, 0.3, 60);
        }
        assert!(!interval.is_over(REST, now));
        interval.hurry();
        assert!(interval.is_over(REST, now));
    }
}
