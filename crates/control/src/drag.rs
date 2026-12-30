//! The places where the user drags joints to, until each joint arrives or comes no nearer.

use std::time::Duration;

/// A dragged joint this close to its goal has arrived, in motor radians.
const ARRIVED: f64 = 0.004;
/// A joint must come nearer by this much, in motor radians, to count as still moving.
const NEARER: f64 = 0.001;
/// A joint that came no nearer for this long has got as far as it can. Gears that give way under
/// load, for example, hold a joint a little short of its goal.
const PATIENCE: Duration = Duration::from_secs(2);

/// One joint on its way.
#[derive(Clone, Copy, Debug)]
struct Goal {
    position: f64,
    /// The smallest distance so far in motor radians, and when it was reached.
    nearest: Option<(f64, Duration)>,
}

/// The goals of all joints. `None` for a joint that is not dragged.
pub(crate) struct Dragging(Vec<Option<Goal>>);

impl Dragging {
    pub fn new(joints: usize) -> Self {
        Self(vec![None; joints])
    }

    /// Gives a joint its goal.
    pub fn send(&mut self, joint: usize, position: f64) {
        self.0[joint] = Some(Goal {
            position,
            nearest: None,
        });
    }

    /// Ends the drag of one joint.
    pub fn release(&mut self, joint: usize) {
        self.0[joint] = None;
    }

    /// Ends the drags that arrived or came no nearer for some time. Returns the joints that go
    /// on, with their goals. `per_joint` is the turn of the motor for one unit of each joint.
    pub fn going_on(
        &mut self,
        present: &[f64],
        per_joint: &[f64],
        now: Duration,
    ) -> Vec<(usize, f64)> {
        for ((slot, here), per) in self.0.iter_mut().zip(present).zip(per_joint) {
            let Some(goal) = slot else { continue };
            let left = (goal.position - here).abs() * per;
            let (nearest, since) = *goal.nearest.get_or_insert((left, now));
            if left < nearest - NEARER {
                goal.nearest = Some((left, now));
            } else if now.saturating_sub(since) > PATIENCE {
                *slot = None;
                continue;
            }
            if left <= ARRIVED {
                *slot = None;
            }
        }
        let goals = self.0.iter().enumerate();
        goals
            .filter_map(|(joint, goal)| Some((joint, goal.as_ref()?.position)))
            .collect()
    }

    /// Whether no joint is dragged any more.
    pub fn is_over(&self) -> bool {
        self.0.iter().all(Option::is_none)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CYCLE: Duration = Duration::from_millis(20);

    /// Drags one joint from 0 to 0.2 and returns the seconds until the drag ends.
    fn ends_after(at: impl Fn(f64) -> f64) -> f64 {
        let mut dragging = Dragging::new(1);
        dragging.send(0, 0.2);
        let mut now = Duration::ZERO;
        while !dragging.is_over() {
            assert!(now < Duration::from_secs(60), "the drag never ends");
            dragging.going_on(&[at(now.as_secs_f64())], &[1.0], now);
            now += CYCLE;
        }
        now.as_secs_f64()
    }

    #[test]
    fn a_joint_that_arrives_ends_at_once() {
        assert!((ends_after(|time| (0.1 * time).min(0.2)) - 2.0).abs() < 0.1);
    }

    #[test]
    fn a_joint_that_is_held_short_of_its_goal_ends_too() {
        let end = ends_after(|time| (0.1 * time).min(0.19));
        assert!((3.8..4.1).contains(&end), "{end}");
    }

    #[test]
    fn a_slow_joint_keeps_its_time() {
        assert!(ends_after(|time| 0.005 * time) > 30.0);
    }
}
