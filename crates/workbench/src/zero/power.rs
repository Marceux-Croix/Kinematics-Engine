//! Notices that a motor that counts its steps lost its power or its connection. Its count then says
//! nothing about where it stands.

use device::MotorState;
use std::{
    collections::HashMap,
    time::{Duration, Instant},
};

/// No answer for this time means that the motor is gone. The safety process gives one up after 2
/// missed answers, and a busy computer can delay the readings for a moment.
const SILENCE: Duration = Duration::from_secs(1);
/// A count that jumps by more than this (radians) between two readings began again. No motor turns
/// so far in one cycle: at the top speed of 0.3 radians per second it takes a second.
const JUMP: f64 = 0.3;
/// Two readings that lie farther apart than this say nothing about a jump.
const APART: Duration = Duration::from_millis(500);

/// The last reading of each counting motor.
#[derive(Default)]
pub struct PowerWatch {
    last: HashMap<String, Last>,
}

struct Last {
    /// The time in the reading, and when it was first seen.
    time: Duration,
    seen: Instant,
    position: f64,
}

impl PowerWatch {
    /// Takes the newest reading of one motor. Returns whether its count can no longer be trusted. A
    /// motor that cannot be read at all has none.
    pub fn is_lost(&mut self, id: &str, state: Option<&MotorState>, now: Instant) -> bool {
        let Some((time, position)) = state.and_then(|s| Some((s.time, s.position?))) else {
            // Before the first reading, nothing was there to lose.
            return self.last.contains_key(id);
        };
        let new = Last {
            time,
            seen: now,
            position,
        };
        let Some(last) = self.last.get_mut(id) else {
            self.last.insert(id.into(), new);
            return false;
        };
        if last.time == time {
            return now - last.seen > SILENCE;
        }
        let is_near = time.saturating_sub(last.time) < APART;
        let has_jumped = is_near && (position - last.position).abs() > JUMP;
        *last = new;
        has_jumped
    }

    /// Forgets the readings, because the counts were just corrected.
    pub fn restart(&mut self) {
        self.last.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use device::MotorId;

    fn state(millis: u64, position: f64) -> MotorState {
        MotorState {
            id: MotorId("1".into()),
            time: Duration::from_millis(millis),
            position: Some(position),
            velocity: None,
            load: None,
            temperature_celsius: None,
            power_watts: None,
        }
    }

    #[test]
    fn a_motor_that_turns_keeps_its_count() {
        let (mut watch, start) = (PowerWatch::default(), Instant::now());
        for cycle in 0..500 {
            let time = 20 * cycle;
            let now = start + Duration::from_millis(time);
            let turning = state(time, 0.006 * cycle as f64);
            assert!(!watch.is_lost("1", Some(&turning), now));
        }
    }

    #[test]
    fn a_count_that_begins_again_is_noticed() {
        let (mut watch, now) = (PowerWatch::default(), Instant::now());
        assert!(!watch.is_lost("1", Some(&state(0, 1.2)), now));
        assert!(watch.is_lost("1", Some(&state(20, 0.0)), now));
        watch.restart();
        assert!(!watch.is_lost("1", Some(&state(40, 0.0)), now));
    }

    #[test]
    fn a_motor_that_stops_answering_is_noticed() {
        let (mut watch, now) = (PowerWatch::default(), Instant::now());
        assert!(!watch.is_lost("1", None, now), "it never answered");
        assert!(!watch.is_lost("1", Some(&state(0, 1.2)), now));
        let soon = now + Duration::from_millis(100);
        assert!(!watch.is_lost("1", Some(&state(0, 1.2)), soon));
        let late = now + 2 * SILENCE;
        assert!(watch.is_lost("1", Some(&state(0, 1.2)), late));
        assert!(watch.is_lost("1", None, late));
    }
}
