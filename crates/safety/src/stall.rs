//! Notices a motor that is blocked: it is told to go somewhere and its position does not change. How
//! often the goal changes makes no difference.
//!
//! This cannot notice a blocked open-loop stepper. Its position is counted from the steps that were
//! sent (`MotorInfo::counts_position`), and the count goes on while the motor stands still. For such
//! a motor this finds only a controller that sends no steps. `Limits::counted_speed` and
//! `Limits::counted_torque` keep the harm small, and only a camera shows whether the motor moved.

/// A motor that does not move this far (radians) from its goal is taken to be blocked.
const FAR: f64 = 0.05;
/// Control cycles that a motor has to move.
const PATIENCE: u32 = 12;
/// The movement in radians that it must make in that time, in either direction. A motor at 0.02
/// radians per second makes it.
const MOVED: f64 = 0.0045;

/// The movement of one motor toward its goals.
#[derive(Default)]
pub(crate) struct Stall {
    /// Lowest and highest position since the motor last moved by `MOVED`, in radians.
    seen: Option<[f64; 2]>,
    /// Control cycles far from the goal since then.
    stuck: u32,
    /// Control cycles in a row near the goal.
    near: u32,
    /// The side on which the goal lies: 1 above the motor, -1 below, 0 before the first far goal.
    side: f64,
    /// Whether the motor already got new time for a goal on the other side.
    turned: bool,
}

impl Stall {
    /// Takes the position and the goal of one control cycle, in radians. No goal means that the
    /// motor is not asked to move, and starts the watch again.
    pub fn watch(&mut self, position: f64, goal: Option<f64>) {
        let Some(goal) = goal else {
            *self = Self::default();
            return;
        };
        let [low, high] = self.seen.unwrap_or([position; 2]);
        let seen = [low.min(position), high.max(position)];
        self.seen = Some(seen);
        if seen[1] - seen[0] > MOVED {
            self.start_again(position);
            self.turned = false;
        }
        let to_go = goal - position;
        if to_go.abs() <= FAR {
            // One near goal between far ones must not hide a blocked motor.
            self.near += 1;
            if self.near > PATIENCE {
                *self = Self::default();
            }
            return;
        }
        self.near = 0;
        // A slow motor that turns around passes the same places again, so it needs new time. It
        // gets that once until it moves, or a goal that jumps to and fro would hide a block.
        if to_go * self.side < 0.0 && !self.turned {
            self.start_again(position);
            self.turned = true;
        }
        self.side = to_go.signum();
        self.stuck += 1;
    }

    /// Whether the motor had its time and did not move.
    pub fn is_blocked(&self) -> bool {
        self.stuck > PATIENCE
    }

    /// Gives the motor new time to move away from `position`.
    fn start_again(&mut self, position: f64) {
        self.seen = Some([position; 2]);
        self.stuck = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Feeds one (position, goal) pair for each cycle and returns the first cycle with a block.
    fn blocked_at(cycles: impl IntoIterator<Item = (f64, f64)>) -> Option<usize> {
        let mut stall = Stall::default();
        cycles.into_iter().position(|(position, goal)| {
            stall.watch(position, Some(goal));
            stall.is_blocked()
        })
    }

    #[test]
    fn no_goal_hides_a_blocked_motor() {
        let goals: [fn(u32) -> f64; 5] = [
            |_| 0.3,
            |cycle| 0.1 + 0.001 * f64::from(cycle),
            // Jumps from side to side, each cycle and more slowly.
            |cycle| if cycle % 2 == 0 { 0.3 } else { -0.3 },
            |cycle| if cycle % 10 < 5 { 0.3 } else { -0.3 },
            // Jumps between near and far.
            |cycle| if cycle % 2 == 0 { 0.3 } else { 0.04 },
        ];
        for (number, goal) in goals.iter().enumerate() {
            let at = blocked_at((0..100).map(|cycle| (0.0, goal(cycle))));
            assert!(at.is_some_and(|at| at <= 30), "goal {number}: {at:?}");
        }
    }

    #[test]
    fn a_shaking_sensor_does_not_hide_a_blocked_motor() {
        let shake = |cycle: u32| 0.004 * f64::from(cycle % 2);
        assert!(blocked_at((0..100).map(|cycle| (shake(cycle), 0.3))).is_some());
    }

    #[test]
    fn a_motor_that_holds_near_its_goal_is_not_blocked() {
        assert_eq!(blocked_at((0..500).map(|_| (0.0, 0.045))), None);
    }

    #[test]
    fn slow_motion_that_turns_around_is_not_a_block() {
        // 0.025 radians per second is little more than the speed that counts as moving.
        for half in 5..60 {
            let mut position = 0.0;
            let cycles = (0..600).map(|cycle| {
                let way = if (cycle / half) % 2 == 0 { 1.0 } else { -1.0 };
                position += way * 0.0005;
                (position, position + way * 0.2)
            });
            let at = blocked_at(cycles.collect::<Vec<_>>());
            // Turning around within 9 cycles never makes `MOVED`.
            assert!(at.is_none() || half < 10, "turns every {half}: {at:?}");
        }
    }

    #[test]
    fn time_spent_near_the_goal_gives_a_slow_start_its_full_time() {
        let far = |count| std::iter::repeat_n((0.0, 0.3), count);
        let near = std::iter::repeat_n((0.0, 0.0), 13);
        assert_eq!(blocked_at(far(10).chain(near).chain(far(12))), None);
        assert_eq!(blocked_at(far(13)), Some(12));
    }
}
