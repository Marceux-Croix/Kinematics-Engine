//! The learned machine as this crate uses it: how the motors move the tip up and down, and which
//! part is the lowest.

use crate::{TouchError, far_end::FEWEST};
use device::MotorInfo;
use mechanism::{JointId, Mechanism, MotorDrives, link_poses, solve_passive};
use motion::{Tip, tip_step};
use nalgebra::{Point3, Vector3};

/// Kept free before the end of the range of a joint or a motor, in radians.
const MARGIN: f64 = 0.02;

/// A model with its tip and its motors at a known position.
pub(crate) struct Machine<'a> {
    pub model: &'a Mechanism,
    pub tip: Tip,
    pub drives: MotorDrives,
    /// Lowest and highest position of each joint and of each motor.
    pub ranges: Vec<[f64; 2]>,
    motor_ranges: Vec<[f64; 2]>,
    /// Motor and joint positions that belong together.
    motors_now: Vec<f64>,
    joints_now: Vec<f64>,
    /// Lowest place of each part at that position.
    pub lows_at_start: Vec<f64>,
}

impl<'a> Machine<'a> {
    /// `motors` and `positions` are in the order of the motors in the model.
    pub fn new(
        model: &'a Mechanism,
        tip: Tip,
        motors: &[MotorInfo],
        positions: Vec<f64>,
    ) -> Result<Self, TouchError> {
        let inside = |[low, high]: [f64; 2]| match high - low > 2.0 * MARGIN {
            true => [low + MARGIN, high - MARGIN],
            false => [0.5 * (low + high); 2],
        };
        let mut machine = Self {
            model,
            tip,
            drives: MotorDrives::of(model),
            ranges: model
                .joints
                .iter()
                .map(|joint| inside(joint.range.value))
                .collect(),
            motor_ranges: motors.iter().map(|motor| inside(motor.range)).collect(),
            joints_now: vec![],
            lows_at_start: vec![],
            motors_now: positions,
        };
        machine.joints_now = machine.joints(&machine.motors_now);
        machine.lows_at_start = machine.lows(&machine.joints_now);
        match machine.place(&machine.joints_now).is_some() {
            true => Ok(machine),
            false => Err(TouchError::NoTip),
        }
    }

    /// Returns the joint positions that belong to motor positions.
    pub fn joints(&self, motors: &[f64]) -> Vec<f64> {
        let at = |address: &mechanism::MotorAddress| {
            let mut all = self.model.actuators.iter();
            Some(motors[all.position(|motor| motor.address == *address)?])
        };
        let map = &self.model.actuation;
        let joint = |index| map.joint_position(JointId(index), at).unwrap_or(0.0);
        let positions: Vec<f64> = (0..self.model.joints.len()).map(joint).collect();
        solve_passive(self.model, &positions)
    }

    /// Returns the motor positions that belong to joint positions.
    pub fn motors(&self, joints: &[f64]) -> Vec<f64> {
        let driven = (0..joints.len()).filter(|&joint| self.drives.is_driven(joint));
        let change: Vec<(usize, f64)> = driven
            .map(|joint| (joint, joints[joint] - self.joints_now[joint]))
            .collect();
        let mut motors = self.motors_now.clone();
        for (address, way) in self.drives.motor_changes(&change) {
            let mut all = self.model.actuators.iter();
            if let Some(index) = all.position(|motor| motor.address == *address) {
                motors[index] += way;
            }
        }
        motors
    }

    pub fn place(&self, joints: &[f64]) -> Option<Point3<f64>> {
        self.tip.place(self.model, joints)
    }

    pub fn height(&self, joints: &[f64]) -> f64 {
        self.place(joints).map_or(f64::NAN, |place| place.z)
    }

    /// Returns the way up as the link of the tip sees it.
    pub fn direction(&self, joints: &[f64]) -> Vector3<f64> {
        let poses = link_poses(self.model, joints);
        poses.map_or(Vector3::zeros(), |poses| {
            poses[self.tip.link.0].rotation.inverse() * Vector3::z()
        })
    }

    /// Returns how far the tip rises for each radian of each motor. A push from below turns the
    /// motors in this proportion.
    pub fn rise(&self, motors: &[f64]) -> Vec<f64> {
        const LITTLE: f64 = 1e-5;
        let height = |motor: usize, by: f64| {
            let mut moved = motors.to_vec();
            moved[motor] += by;
            self.height(&self.joints(&moved))
        };
        let slope = |motor| (height(motor, LITTLE) - height(motor, -LITTLE)) / (2.0 * LITTLE);
        (0..motors.len()).map(slope).collect()
    }

    /// Returns joint positions with the tip higher by `by` at the same place. `None` when the
    /// machine cannot do this inside its ranges.
    pub fn raised(&self, joints: &[f64], by: f64) -> Option<Vec<f64>> {
        let step = tip_step(self.model, &self.tip, joints, &(Vector3::z() * by))?;
        let moved: Vec<f64> = joints
            .iter()
            .zip(step)
            .map(|(at, step)| at + step)
            .collect();
        self.is_inside(&moved)
            .then(|| solve_passive(self.model, &moved))
    }

    /// Returns joint positions near these with the tip at a height, wherever that is.
    pub fn at_height(&self, joints: &[f64], height: f64, close: f64) -> Option<Vec<f64>> {
        const ROUNDS: usize = 25;
        const LARGEST: f64 = 0.2;
        let mut joints = joints.to_vec();
        for _ in 0..ROUNDS {
            let away = height - self.height(&joints);
            if away.abs() < close {
                return self.is_inside(&joints).then_some(joints);
            }
            let mut slopes = vec![0.0; joints.len()];
            for (joint, slope) in slopes.iter_mut().enumerate() {
                let mut moved = joints.clone();
                moved[joint] += 1e-5;
                *slope = (self.height(&moved) - height + away) / 1e-5;
            }
            let effect = self.drives.effect().transpose() * nalgebra::DVector::from_vec(slopes);
            let square = effect.norm_squared();
            if square < 1e-12 {
                return None;
            }
            let steps = &effect * (away / square);
            let share = (LARGEST / steps.amax()).min(1.0);
            let steps: Vec<f64> = steps.iter().map(|step| step * share).collect();
            self.drives.step_within(&mut joints, &steps, &self.ranges);
            joints = solve_passive(self.model, &joints);
        }
        None
    }

    /// Returns whether the tip is the part that touches first. Each other moving part must be higher
    /// than the lowest place of the tip by `room`, or above the height `free`, above which nothing
    /// is, or not lower than it was at the start. The base and the parts on it do not count,
    /// because they stand on the surface.
    pub fn is_tip_lowest(&self, joints: &[f64], room: f64, free: f64) -> bool {
        let enough = (self.height(joints) - self.tip_radius() + room).min(free);
        let lows = self.lows(joints);
        let mut both = lows.iter().zip(&self.lows_at_start);
        !lows.is_empty() && both.all(|(low, at_start)| *low >= enough.min(at_start - 1e-9))
    }

    /// Returns the lowest place of each moving part that a moving part carries. For the part with
    /// the tip it is that of its other end. Empty when the graph is not valid.
    pub fn lows(&self, joints: &[f64]) -> Vec<f64> {
        let Ok(poses) = link_poses(self.model, joints) else {
            return vec![];
        };
        let carried = self.model.joints.iter().filter(|joint| joint.parent.0 != 0);
        let low = |link: usize| {
            let body = &self.model.links[link];
            let height = |place: &Point3<f64>| (poses[link] * place).z;
            let starts = body.shape.iter().map(|(start, ..)| height(start));
            let seen = body.points.iter().map(|point| height(&point.value));
            let bars = body.shape.iter();
            let bars = bars.map(|(start, end, radius)| height(start).min(height(end)) - radius);
            let lowest =
                |heights: &mut dyn Iterator<Item = f64>| heights.fold(f64::INFINITY, f64::min);
            if link == self.tip.link.0 {
                lowest(&mut starts.into_iter())
            } else if body.points.len() >= FEWEST {
                // The rough bars only join the joints: a part can go far beyond them, like a finger
                // next to a jaw, or end long before the next axis is reached.
                lowest(&mut starts.chain(seen))
            } else {
                lowest(&mut bars.into_iter())
            }
        };
        carried.map(|joint| low(joint.child.0)).collect()
    }

    /// Returns how thick the part is around its tip. A seen point is on the outside already.
    pub fn tip_radius(&self) -> f64 {
        let link = &self.model.links[self.tip.link.0];
        match link.points.len() < FEWEST {
            true => link.shape.last().map_or(0.0, |bar| bar.2),
            false => 0.0,
        }
    }

    fn is_inside(&self, joints: &[f64]) -> bool {
        let motors = self.motors(joints);
        let within = |(at, [low, high]): (&f64, &[f64; 2])| (low - 1e-9..=high + 1e-9).contains(at);
        joints.iter().zip(&self.ranges).all(within)
            && motors.iter().zip(&self.motor_ranges).all(within)
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use device::MotorBus;
    use motion::find_tip;
    use sim::{Clock, SimMotorBus, SimWorld, desktop_arm};

    /// Runs `test` on the exact model of a simulated arm whose motors do not turn like its joints.
    pub(crate) fn with_machine(test: impl FnOnce(&Machine)) {
        let design = desktop_arm();
        let mut bus = SimMotorBus::new(SimWorld::new(design.clone(), Clock::manual()));
        let motors = bus.scan().unwrap();
        let at = |motor: &MotorInfo| bus.read(&motor.id).unwrap().position.unwrap();
        let positions = motors.iter().map(at).collect();
        let tip = find_tip(&design.mechanism).unwrap();
        test(&Machine::new(&design.mechanism, tip, &motors, positions).unwrap());
    }

    #[test]
    fn motors_and_joints_belong_together() {
        with_machine(|machine| {
            let joints = [0.1, 0.6, 0.4, -0.3, 0.2, 0.5];
            let back = machine.joints(&machine.motors(&joints));
            assert!(
                back.iter().zip(joints).all(|(a, b)| (a - b).abs() < 1e-12),
                "{back:?}"
            );
        });
    }

    #[test]
    fn the_tip_goes_straight_up_and_to_any_height() {
        with_machine(|machine| {
            let joints = [0.0, 0.8, 0.9, 0.0, 0.4, 0.0];
            let before = machine.place(&joints).unwrap();
            let after = machine
                .place(&machine.raised(&joints, 0.002).unwrap())
                .unwrap();
            assert!((after - before - Vector3::z() * 0.002).norm() < 1e-4);
            let low = machine.at_height(&joints, 0.05, 1e-4).unwrap();
            assert!((machine.height(&low) - 0.05).abs() < 1e-4);
            assert_eq!(machine.at_height(&joints, 2.0, 1e-4), None);
        });
    }

    #[test]
    fn a_push_from_below_turns_the_motors_like_a_rise() {
        with_machine(|machine| {
            let joints = [0.0, 0.8, 0.9, 0.0, 0.4, 0.0];
            let motors = machine.motors(&joints);
            let rise = machine.rise(&motors);
            // The first motor turns about the upright axis. The second one turns backward.
            assert!(rise[0].abs() < 1e-6 && rise[1] > 0.1, "{rise:?}");
        });
    }

    #[test]
    fn a_seen_point_below_the_tip_makes_it_not_the_lowest() {
        with_machine(|machine| {
            let down = [0.0, 0.8, 1.0, 0.0, 1.2, 0.0];
            let mut model = machine.model.clone();
            let far = mechanism::Learned::estimated(Point3::new(0.02, 0.0, 0.1), 0.0);
            model.links[5].points = vec![far; FEWEST];
            let machine = Machine {
                model: &model,
                drives: machine.drives.clone(),
                ranges: machine.ranges.clone(),
                motor_ranges: machine.motor_ranges.clone(),
                motors_now: machine.motors_now.clone(),
                joints_now: machine.joints_now.clone(),
                lows_at_start: machine.lows_at_start.clone(),
                tip: machine.tip,
            };
            assert!(!machine.is_tip_lowest(&down, 0.01, 1.0));
        });
    }

    #[test]
    fn the_tip_is_the_lowest_part_only_when_it_points_down() {
        with_machine(|machine| {
            let down = [0.0, 0.8, 1.0, 0.0, 1.2, 0.0];
            assert!(machine.is_tip_lowest(&down, 0.01, 1.0));
            // The elbow is low and the tip points up.
            let up = [0.0, 1.6, -1.5, 0.0, 0.0, 0.0];
            assert!(!machine.is_tip_lowest(&up, 0.0, 1.0));
            assert!(
                machine.is_tip_lowest(&up, 0.0, 0.02),
                "all parts are where nothing is"
            );
        });
    }
}
