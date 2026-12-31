//! Looks at a machine again and adds what the cameras see to the data of an earlier run.
//!
//! Nothing tells whether a camera still stands where it stood. So each camera opens a new view,
//! as after a bump: it counts as a new camera with points of its own. The machine is the same,
//! so one calculation can use the old and the new pictures together. For that, the machine must
//! stand at the same reference pose when the new view opens.

use crate::{
    look::{Eyes, LearnError},
    routine::{Guide, Plan, Tools, Watched, counting, motors_with_positions, moves_alone, watch},
    watcher::Watcher,
    within::Within,
};
use device::MotorId;
use estimator::Observations;

/// Mixed poses that the progress display expects: one round for one joint.
const USUAL_MIXES: usize = 10;
/// A motor that is this near to its place in the reference pose stands there.
const CLOSE: f64 = 5e-4;
/// Farther away than this, the new pictures would not show the reference pose.
const TOO_FAR: f64 = 0.01;
/// Most times that the goals are corrected.
const TRIES: usize = 3;

/// What an earlier run left.
pub struct Earlier {
    /// All that was seen, as in `Watched::seen`.
    pub seen: Observations,
    /// The motors, in the order of the positions in `seen`.
    pub motors: Vec<MotorId>,
    /// The lowest and the highest position of each motor, as far as the ends are known. Infinite
    /// where they are not. No move of the new look goes past them.
    pub ranges: Vec<[f64; 2]>,
}

/// Goes back to the reference pose of an earlier run, opens a new view for each camera, and
/// moves as the explorer in `tools` asks. With a `JointExplorer`, that shows one joint.
///
/// The answer has the old and the new data. The old views keep their numbers, so camera 0 is
/// still the frame of every answer. `Watched::views` names the new views. The machine goes
/// straight to the reference pose, so the way there must be free.
pub fn watch_again(tools: Tools, plan: &Plan, earlier: Earlier) -> Result<Watched, LearnError> {
    let Earlier {
        seen,
        motors,
        ranges,
    } = earlier;
    let present = motors_with_positions(tools.bus)?;
    let is_same = present.len() == motors.len() && motors.iter().all(|m| present.contains(m));
    if motors.is_empty()
        || !is_same
        || seen.motor_count() != motors.len()
        || ranges.len() != motors.len()
    {
        return Err(LearnError::OtherMotors);
    }
    // Steps that were lost since the earlier run would put the old and the new pictures at different
    // reference poses, and the old points cannot be looked for from here.
    if counting(tools.bus, &motors)?.contains(&true) {
        return Err(LearnError::OnlyCounted);
    }
    let count = motors.len();
    let mut eyes = Eyes {
        bus: tools.bus,
        cameras: tools.cameras,
        wait: tools.wait,
        shift: vec![0.0; count],
        motors,
        pictures: plan.pictures,
    };
    let start = return_to(&mut eyes, &seen.motors[0], plan.take_up)?;
    let mut explorer = Within::new(tools.explorer, &ranges, &seen.motors[0], plan.take_up);
    let start_position = seen.motors[0].clone();
    let mut watcher = Watcher::new(seen, eyes, tools.tracker, plan, start, tools.rest);
    watcher.open_views()?;
    // The new points must show which motor moves them. Without these moves, joints that were known
    // before can get lost. Half the reach also works, but it saves only half a minute.
    let mut alone = moves_alone(count, plan.reach);
    for (motor, turn) in &mut alone {
        *turn = explorer.cut_turn(*motor, start_position[*motor], *turn);
    }
    let guide = Guide {
        explorer: &mut explorer,
        progress: tools.progress,
        draft: tools.draft,
        mixes: USUAL_MIXES,
    };
    watch(watcher, alone, guide)
}

/// Goes to a pose that the motors reported earlier, and returns the goals that lead there. A
/// motor that carries weight stops a little short of its goal, and does so again when its old
/// position is the goal. So the goals are corrected by what is missing.
fn return_to(eyes: &mut Eyes, reference: &[f64], take_up: f64) -> Result<Vec<f64>, LearnError> {
    let mut goals = reference.to_vec();
    let mut best = (f64::INFINITY, goals.clone());
    eyes.move_from_below(&goals, take_up)?;
    for _ in 0..TRIES {
        let at = eyes.positions()?;
        let missing: Vec<f64> = reference.iter().zip(&at).map(|(a, b)| a - b).collect();
        let most = missing.iter().map(|way| way.abs()).fold(0.0, f64::max);
        if most < CLOSE {
            return Ok(goals);
        }
        if most < best.0 {
            best = (most, goals.clone());
        }
        for (goal, missing) in goals.iter_mut().zip(missing) {
            *goal += missing;
        }
        let below: Vec<f64> = goals.iter().map(|goal| goal - take_up).collect();
        // When something holds a motor, another push does not help.
        if !(eyes.try_move_to(&below)? && eyes.try_move_to(&goals)?) {
            break;
        }
    }
    let (most, goals) = best;
    if most > TOO_FAR {
        return Err(LearnError::NotAtReference);
    }
    eyes.move_from_below(&goals, take_up)?;
    Ok(goals)
}

#[cfg(test)]
mod tests {
    use super::*;
    use device::{DeviceError, MotorBus, MotorInfo, MotorState};
    use std::time::Duration;

    /// One motor that stops this far below each goal, and never below a stop.
    struct Weighed {
        droop: f64,
        lowest: f64,
        goal: f64,
    }

    impl MotorBus for Weighed {
        fn scan(&mut self) -> Result<Vec<MotorInfo>, DeviceError> {
            Ok(vec![])
        }
        fn read(&mut self, id: &MotorId) -> Result<MotorState, DeviceError> {
            Ok(MotorState {
                id: id.clone(),
                time: Duration::ZERO,
                position: Some((self.goal - self.droop).max(self.lowest)),
                velocity: None,
                load: None,
                power_watts: None,
                temperature_celsius: None,
            })
        }
        fn set_goal(&mut self, _: &MotorId, position: f64) -> Result<(), DeviceError> {
            self.goal = position;
            Ok(())
        }
        fn set_caps(&mut self, _: &MotorId, _: f64, _: f64) -> Result<(), DeviceError> {
            Ok(())
        }
        fn set_torque(&mut self, _: &MotorId, _: bool) -> Result<(), DeviceError> {
            Ok(())
        }
    }

    fn go_back(mut bus: Weighed) -> Result<Vec<f64>, LearnError> {
        let mut eyes = Eyes {
            bus: &mut bus,
            cameras: &mut [],
            wait: &mut |_| {},
            motors: vec![MotorId("1".into())],
            shift: vec![0.0],
            pictures: 1,
        };
        return_to(&mut eyes, &[0.5], 0.0)
    }

    #[test]
    fn a_motor_that_stops_short_still_comes_back_to_the_same_place() {
        let bus = Weighed {
            droop: 0.004,
            lowest: -1.0,
            goal: 0.0,
        };
        let goals = go_back(bus).unwrap();
        assert!((goals[0] - 0.504).abs() < 1e-9);
    }

    #[test]
    fn a_reference_pose_that_is_blocked_is_an_error() {
        let bus = Weighed {
            droop: 0.0,
            lowest: 0.52,
            goal: 0.0,
        };
        assert_eq!(go_back(bus), Err(LearnError::NotAtReference));
    }
}
