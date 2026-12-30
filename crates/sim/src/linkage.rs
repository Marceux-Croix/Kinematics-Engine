//! How the joints of a machine follow its motors, when a motor does not turn one
//! joint each: gears, one motor on several parts, and closed loops, which are solved
//! exactly.

use crate::motor::Servo;
use std::f64::consts::{PI, TAU};

/// Motors that drive joints through gears or closed loops.
#[derive(Clone, Debug)]
pub struct Linkage {
    /// Hard stops of each motor, in radians.
    pub stops: Vec<[f64; 2]>,
    /// Motor positions at the start.
    pub start: Vec<f64>,
    /// One for each joint.
    pub follows: Vec<Follow>,
}

/// How one joint follows its motor. `motor` is the number of the motor.
#[derive(Clone, Copy, Debug)]
pub enum Follow {
    /// `offset + ratio * motor`.
    Geared {
        motor: usize,
        ratio: f64,
        offset: f64,
    },
    /// The joint between the crank and the coupler of a four-bar.
    Coupler { motor: usize, bar: FourBar },
    /// The joint between the ground and the rocker of a four-bar.
    Rocker { motor: usize, bar: FourBar },
}

/// A planar loop of four bars. The ground pivot of the crank is at the origin and
/// that of the rocker at `(ground, 0)`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FourBar {
    /// Length of the bar that the motor turns, in meters.
    pub crank: f64,
    /// Length of the bar that joins the crank to the rocker, in meters.
    pub coupler: f64,
    /// Length of the bar that swings about the second ground pivot, in meters.
    pub rocker: f64,
    /// Distance between the two ground pivots, in meters.
    pub ground: f64,
    /// Angle of the crank when its motor is at zero.
    pub crank_at_zero: f64,
}

impl FourBar {
    /// Directions of the coupler and the rocker for a crank angle. Valid for every
    /// angle when `closes` holds.
    pub fn angles(&self, crank: f64) -> [f64; 2] {
        let pin = [self.crank * crank.cos(), self.crank * crank.sin()];
        let toward = [self.ground - pin[0], -pin[1]];
        let span = toward[0].hypot(toward[1]);
        let along = (self.coupler.powi(2) - self.rocker.powi(2) + span.powi(2)) / (2.0 * span);
        let across = (self.coupler.powi(2) - along.powi(2)).max(0.0).sqrt();
        let unit = toward.map(|value| value / span);
        // Always the same side of the line, so that the loop never flips over.
        let meet = [
            pin[0] + along * unit[0] - across * unit[1],
            pin[1] + along * unit[1] + across * unit[0],
        ];
        [
            (meet[1] - pin[1]).atan2(meet[0] - pin[0]),
            meet[1].atan2(meet[0] - self.ground),
        ]
    }

    /// Whether the loop closes at every crank angle, with `room` to spare.
    pub fn closes(&self, room: f64) -> bool {
        self.ground - self.crank > (self.coupler - self.rocker).abs() + room
            && self.ground + self.crank < self.coupler + self.rocker - room
    }

    /// How far each angle is from where it is with the motor at zero.
    fn turns(&self, motor: f64) -> [f64; 2] {
        let now = self.angles(self.crank_at_zero + motor);
        let first = self.angles(self.crank_at_zero);
        [0, 1].map(|i| (now[i] - first[i] + PI).rem_euclid(TAU) - PI)
    }
}

impl Linkage {
    /// Joint positions for motor positions.
    pub fn joints(&self, motors: &[f64]) -> Vec<f64> {
        let follow = |follow: &Follow| match *follow {
            Follow::Geared {
                motor,
                ratio,
                offset,
            } => offset + ratio * motors[motor],
            // The coupler turns with the crank that carries it.
            Follow::Coupler { motor, bar } => bar.turns(motors[motor])[0] - motors[motor],
            Follow::Rocker { motor, bar } => bar.turns(motors[motor])[1],
        };
        self.follows.iter().map(follow).collect()
    }

    /// Lowest and highest position of each joint over the travel of the motors.
    pub fn ranges(&self) -> Vec<[f64; 2]> {
        const STEPS: usize = 2000;
        let mut ranges = vec![[f64::INFINITY, f64::NEG_INFINITY]; self.follows.len()];
        // Every joint follows one motor, so the motors may move together.
        for step in 0..=STEPS {
            let share = step as f64 / STEPS as f64;
            let at = self
                .stops
                .iter()
                .map(|[low, high]| low + share * (high - low));
            for (range, joint) in ranges.iter_mut().zip(self.joints(&at.collect::<Vec<_>>())) {
                *range = [range[0].min(joint), range[1].max(joint)];
            }
        }
        ranges
    }

    /// Moves the motors for `dt` seconds. The weight of the parts is not simulated.
    pub(crate) fn step(&self, servos: &mut [Servo], dt: f64) {
        for (servo, stops) in servos.iter_mut().zip(&self.stops) {
            servo.step(dt, 0.0, *stops);
        }
    }
}
