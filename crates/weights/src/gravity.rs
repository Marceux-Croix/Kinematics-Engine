//! The torque of gravity as a linear function of the masses.
//!
//! Each part has four unknowns: its mass `m` and the three numbers `m * c`, where `c` is the
//! place of its center in the frame of the part. A motor needs the torque that equals the
//! change of the potential energy of all parts for a small turn of the motor. That torque is a
//! sum of the unknowns, each times a number that follows from the geometry alone. Those
//! numbers are the regressor. Lengths are meters when the model has a size.

use crate::Error;
use mechanism::{JointKind, LinkId, Mechanism, link_poses};
use nalgebra::{DMatrix, Vector3};

/// Acceleration of a falling body, in meters per second squared.
pub(crate) const GRAVITY: f64 = 9.81;

/// The geometry of one machine, ready to give regressors.
pub struct Gravity<'a> {
    mechanism: &'a Mechanism,
    /// Meters in one length unit of the model, or 1 when the model has no size.
    meters: f64,
    /// Every link that a joint carries. Each has four columns, in this order.
    links: Vec<LinkId>,
    /// For each joint, whether it carries each of `links`.
    carries: Vec<Vec<bool>>,
}

impl<'a> Gravity<'a> {
    /// Fails for a model that is not valid or has closed loops.
    pub fn new(mechanism: &'a Mechanism) -> Result<Self, Error> {
        // A loop makes some joints follow others in a way that is not linear.
        if !mechanism.loops.is_empty() {
            return Err(Error::Loops);
        }
        mechanism.validate()?;
        let parent = |link: LinkId| mechanism.joints.iter().position(|j| j.child == link);
        let links: Vec<LinkId> = (0..mechanism.links.len())
            .map(LinkId)
            .filter(|link| parent(*link).is_some())
            .collect();
        let mut carries = vec![vec![false; links.len()]; mechanism.joints.len()];
        for (column, link) in links.iter().enumerate() {
            let mut at = *link;
            while let Some(joint) = parent(at) {
                carries[joint][column] = true;
                at = mechanism.joints[joint].parent;
            }
        }
        let scale = mechanism.millimeters_per_unit.as_ref();
        Ok(Self {
            mechanism,
            meters: scale.map_or(1.0, |scale| scale.value / 1000.0),
            links,
            carries,
        })
    }

    pub fn links(&self) -> &[LinkId] {
        &self.links
    }

    pub fn mechanism(&self) -> &'a Mechanism {
        self.mechanism
    }

    pub(crate) fn meters(&self) -> f64 {
        self.meters
    }

    /// The links that a motor lifts.
    pub fn lifted(&self, motor: usize) -> Vec<LinkId> {
        let driven = self.joints_of(motor);
        let carried = |column: &usize| driven.iter().any(|&(j, _)| self.carries[j][*column]);
        (0..self.links.len())
            .filter(carried)
            .map(|column| self.links[column])
            .collect()
    }

    /// The joints that a motor moves, each with its movement for one radian of the motor.
    pub(crate) fn joints_of(&self, motor: usize) -> Vec<(usize, f64)> {
        let address = &self.mechanism.actuators[motor].address;
        let terms = self.mechanism.actuation.terms.iter();
        terms
            .filter(|term| term.motor == *address)
            .map(|term| (term.joint.0, term.ratio))
            .collect()
    }

    /// Number of motors.
    pub fn motors(&self) -> usize {
        self.mechanism.actuators.len()
    }

    /// The regressor at these joint positions: a row for each motor, four columns for each
    /// link of `links` (mass, then mass times center along x, y and z). The product with the
    /// unknowns is the torque that each motor needs, in newton meters.
    pub fn regressor(&self, joints: &[f64], up: Vector3<f64>) -> Result<DMatrix<f64>, Error> {
        if joints.len() != self.mechanism.joints.len() {
            return Err(Error::Mismatch);
        }
        let poses = link_poses(self.mechanism, joints)?;
        let down = -GRAVITY * up.normalize();
        let meters = self.meters;
        let mut rows = DMatrix::zeros(self.motors(), 4 * self.links.len());
        for motor in 0..self.motors() {
            for (number, ratio) in self.joints_of(motor) {
                let joint = &self.mechanism.joints[number];
                let frame = poses[joint.child.0];
                let axis = (frame * joint.axis.value).normalize();
                let origin = frame.translation.vector * meters;
                for (column, link) in self.links.iter().enumerate() {
                    if !self.carries[number][column] {
                        continue;
                    }
                    let pose = poses[link.0];
                    let at = 4 * column;
                    match joint.kind.value {
                        JointKind::Rotating => {
                            // -down . (axis x arm) equals -arm . (down x axis).
                            let way = down.cross(&axis);
                            let arm = pose.translation.vector * meters - origin;
                            rows[(motor, at)] -= ratio * way.dot(&arm);
                            let local = pose.rotation.inverse() * way;
                            for k in 0..3 {
                                rows[(motor, at + 1 + k)] -= ratio * local[k];
                            }
                        }
                        // A slide lifts the mass along its axis, wherever the center is.
                        JointKind::Sliding => {
                            rows[(motor, at)] -= ratio * meters * down.dot(&axis);
                        }
                        JointKind::Fixed => {}
                    }
                }
            }
        }
        Ok(rows)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim::desktop_arm;

    /// A slide lifts all that it carries along its axis, wherever the centers are.
    #[test]
    fn a_sliding_joint_lifts_the_mass_along_its_axis() {
        let mut mechanism = desktop_arm().mechanism;
        mechanism.joints[5].kind.value = JointKind::Sliding;
        let gravity = Gravity::new(&mechanism).unwrap();
        let rows = gravity.regressor(&[0.0; 6], Vector3::z()).unwrap();
        // The last axis stands upright at the zero pose.
        assert!((rows[(5, 20)].abs() - GRAVITY).abs() < 1e-9);
        assert!(rows.row(5).columns(21, 3).norm() < 1e-12);
    }

    /// The regressor gives the same torque as the change of potential energy.
    #[test]
    fn matches_the_change_of_the_potential_energy() {
        let mechanism = desktop_arm().mechanism;
        let gravity = Gravity::new(&mechanism).unwrap();
        let up = Vector3::new(0.1, -0.05, 1.0).normalize();
        let unknowns = nalgebra::DVector::from_fn(24, |i, _| match i % 4 {
            0 => 0.2,
            k => 0.002 * k as f64,
        });
        let energy = |q: &[f64]| {
            let poses = link_poses(&mechanism, q).unwrap();
            gravity
                .links()
                .iter()
                .enumerate()
                .map(|(c, link)| {
                    let pose = poses[link.0];
                    let h = Vector3::from_fn(|k, _| unknowns[4 * c + 1 + k]);
                    let moment = pose.rotation * h + pose.translation.vector * unknowns[4 * c];
                    GRAVITY * up.dot(&moment)
                })
                .sum::<f64>()
        };
        let q = [0.3, -0.7, 0.9, 0.4, -0.6, 0.2];
        let torques = gravity.regressor(&q, up).unwrap() * &unknowns;
        for (motor, ratio) in [1.0, -1.0, 1.0, 1.0, -1.0, 1.0].into_iter().enumerate() {
            let mut ahead = q;
            ahead[motor] += 1e-6;
            let change = ratio * (energy(&ahead) - energy(&q)) / 1e-6;
            assert!((torques[motor] - change).abs() < 1e-4, "motor {motor}");
        }
    }
}
