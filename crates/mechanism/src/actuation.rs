//! How motor positions produce joint positions.

use crate::graph::{JointId, MotorAddress};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// One motor's contribution to one joint. The sign of `ratio` is the direction.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ActuationTerm {
    pub motor: MotorAddress,
    pub joint: JointId,
    pub ratio: f64,
}

/// A linear map from motor positions to joint positions: each joint is its offset plus
/// `ratio * motor position` of each of its terms. Several terms may drive one joint,
/// which covers coupled joints.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ActuationMap {
    /// One entry for each pair of a motor and a joint that it moves.
    pub terms: Vec<ActuationTerm>,
    /// Position of a joint when all its motors are at zero. Missing means zero.
    pub joint_offsets: BTreeMap<JointId, f64>,
}

impl ActuationMap {
    /// Returns the position of `joint` for the motor positions that `motor_position` gives.
    /// `None` when no term drives the joint, or when a motor position is missing.
    pub fn joint_position(
        &self,
        joint: JointId,
        motor_position: impl Fn(&MotorAddress) -> Option<f64>,
    ) -> Option<f64> {
        let mut driven = false;
        let mut position = self.joint_offsets.get(&joint).copied().unwrap_or(0.0);
        for term in self.terms.iter().filter(|term| term.joint == joint) {
            position += term.ratio * motor_position(&term.motor)?;
            driven = true;
        }
        driven.then_some(position)
    }

    /// The motor and position that put `joint` at `position`. `None` when the
    /// joint is not driven by exactly one motor that drives nothing else.
    pub fn motor_goal(&self, joint: JointId, position: f64) -> Option<(MotorAddress, f64)> {
        let mut terms = self.terms.iter().filter(|term| term.joint == joint);
        let term = terms.next()?;
        let motor_is_shared = self
            .terms
            .iter()
            .any(|other| other.motor == term.motor && other.joint != joint);
        if terms.next().is_some() || motor_is_shared || term.ratio == 0.0 {
            return None;
        }
        let offset = self.joint_offsets.get(&joint).copied().unwrap_or(0.0);
        Some((term.motor.clone(), (position - offset) / term.ratio))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn term(motor: &str, joint: usize, ratio: f64) -> ActuationTerm {
        ActuationTerm {
            motor: MotorAddress(motor.into()),
            joint: JointId(joint),
            ratio,
        }
    }

    #[test]
    fn reversed_geared_motor_round_trips() {
        let map = ActuationMap {
            terms: vec![term("1", 0, -0.5)],
            joint_offsets: BTreeMap::from([(JointId(0), 0.3)]),
        };
        let (motor, goal) = map.motor_goal(JointId(0), 1.1).unwrap();
        assert_eq!(motor, MotorAddress("1".into()));
        let position = map.joint_position(JointId(0), |_| Some(goal)).unwrap();
        assert!((position - 1.1).abs() < 1e-12);
    }

    #[test]
    fn coupled_joint_sums_its_motors_and_has_no_single_goal() {
        let map = ActuationMap {
            terms: vec![term("1", 0, 1.0), term("2", 0, 2.0)],
            joint_offsets: BTreeMap::new(),
        };
        let position = map.joint_position(JointId(0), |motor| Some(motor.0.parse().unwrap()));
        assert_eq!(position, Some(5.0));
        assert_eq!(map.motor_goal(JointId(0), 1.0), None);
    }
}
