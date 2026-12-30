//! A second family of simulated motors, as its electronics see it: whole numbers in
//! its own units, and a node number for each motor. It shares no format with
//! `SimMotorBus`, so it takes a driver to use it.

use crate::SimWorld;
use std::f64::consts::TAU;

/// Encoder counts in one turn of the output shaft.
pub const COUNTS_PER_TURN: f64 = 16384.0;
/// The count at a shaft angle of zero.
pub const ZERO_COUNT: i32 = 32768;
/// Two turns to each side of zero.
const COUNT_RANGE: [i32; 2] = [0, 65535];
const FIRST_NODE: u16 = 0x141;
/// Hundredths of a turn for each minute, about 2 radians per second.
const TOP_CENTIRPM: u32 = 1900;
const RATED_MILLIAMPS: u16 = 6000;

/// What a motor of this family says about itself.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CountMotor {
    pub node: u16,
    pub model: &'static str,
    pub lowest_count: i32,
    pub highest_count: i32,
    pub top_centirpm: u32,
    pub rated_milliamps: u16,
}

/// One reading of a motor, in the units of this motor family.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CountFeedback {
    /// Time of the reading in microseconds.
    pub micros: u64,
    /// Shaft angle in encoder counts.
    pub position_counts: i32,
    /// Speed in hundredths of a turn for each minute.
    pub speed_centirpm: i32,
    /// Signed motor current, which stands for the torque.
    pub current_milliamps: i16,
    /// Temperature in tenths of a degree Celsius.
    pub temperature_decicelsius: i16,
}

/// Every method returns `None` for a node that does not exist.
pub struct CountServoBus {
    world: SimWorld,
}

impl CountServoBus {
    /// Makes the motor interface of `world`.
    pub fn new(world: SimWorld) -> Self {
        Self { world }
    }

    /// Returns the description of every motor.
    pub fn motors(&self) -> Vec<CountMotor> {
        let joints = self.world.design().mechanism.actuators.len() as u16;
        (0..joints)
            .map(|index| CountMotor {
                node: FIRST_NODE + index,
                model: "simulated count servo",
                lowest_count: COUNT_RANGE[0],
                highest_count: COUNT_RANGE[1],
                top_centirpm: TOP_CENTIRPM,
                rated_milliamps: RATED_MILLIAMPS,
            })
            .collect()
    }

    /// Returns the number of the motor with this node address.
    fn index(&self, node: u16) -> Option<usize> {
        let index = usize::from(node.checked_sub(FIRST_NODE)?);
        (index < self.world.design().mechanism.actuators.len()).then_some(index)
    }

    /// Returns the present reading of a motor.
    pub fn feedback(&self, node: u16) -> Option<CountFeedback> {
        let index = self.index(node)?;
        let servo = self.world.with_servo(index, |servo| servo.clone());
        Some(CountFeedback {
            micros: self.world.clock().now().as_micros() as u64,
            position_counts: ZERO_COUNT + counts(servo.position).round() as i32,
            speed_centirpm: centirpm(servo.velocity).round() as i32,
            current_milliamps: (servo.load * f64::from(RATED_MILLIAMPS)).round() as i16,
            temperature_decicelsius: (10.0 * servo.temperature).round() as i16,
        })
    }

    /// Tells a motor to go to a position in counts, cut to its count range.
    pub fn move_to(&self, node: u16, position_counts: i32) -> Option<()> {
        let index = self.index(node)?;
        let count = position_counts.clamp(COUNT_RANGE[0], COUNT_RANGE[1]);
        let goal = radians(f64::from(count - ZERO_COUNT));
        self.world.with_servo(index, |servo| servo.goal = goal);
        Some(())
    }

    /// Sets the most speed and current that a motor may use, cut to its top values.
    pub fn limit(&self, node: u16, speed_centirpm: u32, current_milliamps: u16) -> Option<()> {
        let index = self.index(node)?;
        let speed = speed_radians(f64::from(speed_centirpm.min(TOP_CENTIRPM)));
        let current = current_milliamps.min(RATED_MILLIAMPS);
        self.world.with_servo(index, |servo| {
            servo.speed_cap = speed;
            servo.torque_cap = f64::from(current) / f64::from(RATED_MILLIAMPS);
        });
        Some(())
    }

    /// A motor that is not enabled gives no torque and can be moved by hand.
    pub fn enable(&self, node: u16, on: bool) -> Option<()> {
        let index = self.index(node)?;
        self.world.with_servo(index, |servo| {
            servo.torque_on = on;
            servo.goal = servo.position;
        });
        Some(())
    }
}

/// Counts of turning, from the zero of the motor.
pub fn counts(radians: f64) -> f64 {
    radians * COUNTS_PER_TURN / TAU
}

/// Converts encoder counts of turning to radians.
pub fn radians(counts: f64) -> f64 {
    counts * TAU / COUNTS_PER_TURN
}

/// Hundredths of a turn for each minute.
pub fn centirpm(radians_per_second: f64) -> f64 {
    radians_per_second * 6000.0 / TAU
}

/// Converts hundredths of a turn for each minute to radians per second.
pub fn speed_radians(centirpm: f64) -> f64 {
    centirpm * TAU / 6000.0
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Clock, cr10};
    use std::time::Duration;

    fn bus() -> (CountServoBus, Clock) {
        let clock = Clock::manual();
        (
            CountServoBus::new(SimWorld::new(cr10(), clock.clone())),
            clock,
        )
    }

    fn run(bus: &CountServoBus, clock: &Clock, seconds: f64) -> CountFeedback {
        for _ in 0..(seconds / 0.02) as usize {
            clock.wait(Duration::from_millis(20));
            bus.feedback(FIRST_NODE);
        }
        bus.feedback(FIRST_NODE).unwrap()
    }

    #[test]
    fn a_motor_moves_in_its_own_units_within_its_limits() {
        let (bus, clock) = bus();
        assert_eq!(bus.motors().len(), 6);
        bus.limit(FIRST_NODE, 500, 3000).unwrap();
        let goal = ZERO_COUNT + 2000;
        bus.move_to(FIRST_NODE, goal).unwrap();
        let moving = run(&bus, &clock, 0.5);
        // 500 hundredths of a turn per minute is 0.52 radians per second.
        assert!((moving.speed_centirpm - 500).abs() <= 1, "{moving:?}");
        let there = run(&bus, &clock, 4.0);
        assert!((there.position_counts - goal).abs() <= 3, "{there:?}");
        assert!(there.current_milliamps.abs() <= 3000);
    }

    /// Farther than the other simulated family reaches.
    #[test]
    fn a_motor_turns_past_half_a_turn() {
        let (bus, clock) = bus();
        bus.limit(FIRST_NODE, TOP_CENTIRPM, RATED_MILLIAMPS)
            .unwrap();
        bus.move_to(FIRST_NODE, ZERO_COUNT + 12000).unwrap();
        let there = run(&bus, &clock, 6.0);
        assert!(
            (there.position_counts - ZERO_COUNT - 12000).abs() <= 3,
            "{there:?}"
        );
    }

    #[test]
    fn an_unknown_node_is_not_answered() {
        let (bus, _) = bus();
        for node in [0, FIRST_NODE - 1, FIRST_NODE + 6] {
            assert!(bus.feedback(node).is_none());
            assert!(bus.move_to(node, ZERO_COUNT).is_none());
        }
    }
}
