//! A model from a complete simulated learning run, kept in a file so that later trials need no
//! new run.

use mechanism::{JointId, Mechanism, MotorAddress};
use serde::{Deserialize, Serialize};
use std::{fs, path::Path};

/// The learned model, and what connects its joints with those of the true design.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Saved {
    /// The name of the simulated arm.
    pub arm: String,
    /// True joint positions and motor positions at the same moment. They differ from what the
    /// design says by the play of the gears.
    pub start: Vec<f64>,
    pub motors: Vec<f64>,
    /// The learned model with its solid shapes.
    pub model: Mechanism,
    /// The joint positions of the model at which the machine rested.
    pub visited: Vec<Vec<f64>>,
}

impl Saved {
    pub fn write(&self, file: &Path) {
        let text = serde_json::to_string(self).expect("plain numbers");
        fs::write(file, text).expect("a folder that can be written");
    }

    pub fn read(file: &Path) -> Self {
        let text = fs::read_to_string(file).expect("a file of a learning run");
        serde_json::from_str(&text).expect("a file that a learning run wrote")
    }

    /// Joint positions of the learned model at true joint positions.
    pub fn to_learned(&self, design: &Mechanism, truth: &[f64]) -> Vec<f64> {
        let motor = |address: &MotorAddress| {
            let term = design
                .actuation
                .terms
                .iter()
                .find(|t| t.motor == *address)?;
            let motor = design
                .actuators
                .iter()
                .position(|a| a.address == *address)?;
            let joint = term.joint.0;
            Some(self.motors[motor] + (truth[joint] - self.start[joint]) / term.ratio)
        };
        (0..self.model.joints.len())
            .map(|joint| self.model.actuation.joint_position(JointId(joint), motor))
            .map(Option::unwrap_or_default)
            .collect()
    }

    /// The true joint positions at joint positions of the learned model. `None` when one of its
    /// joints has more than one motor or none.
    pub fn learned_to_true(&self, design: &Mechanism, learned: &[f64]) -> Option<Vec<f64>> {
        let mut motors = self.motors.clone();
        for (joint, position) in learned.iter().enumerate() {
            let actuation = &self.model.actuation;
            let (address, goal) = actuation.motor_goal(JointId(joint), *position)?;
            motors[design.actuators.iter().position(|a| a.address == address)?] = goal;
        }
        Some(self.to_true(design, &motors))
    }

    /// The true joint positions at positions of the motors.
    pub fn to_true(&self, design: &Mechanism, motors: &[f64]) -> Vec<f64> {
        let mut truth = self.start.clone();
        for term in &design.actuation.terms {
            let motor = design
                .actuators
                .iter()
                .position(|a| a.address == term.motor);
            let motor = motor.expect("a valid design");
            truth[term.joint.0] += term.ratio * (motors[motor] - self.motors[motor]);
        }
        truth
    }
}
