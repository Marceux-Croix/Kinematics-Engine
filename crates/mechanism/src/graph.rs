//! Links as nodes and joints as edges, with loop closures, motors and cameras.

use crate::{actuation::ActuationMap, camera::CameraModel, learned::Learned};
use nalgebra::{Isometry3, Point3, Vector3};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use thiserror::Error;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(transparent)]
pub struct LinkId(pub usize);

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(transparent)]
pub struct JointId(pub usize);

/// An address that only the motor backend understands.
#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(transparent)]
pub struct MotorAddress(pub String);

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Link {
    pub name: String,
    /// Tracked surface points in the link frame.
    pub points: Vec<Learned<Point3<f64>>>,
    /// Capsules for collision checks and display: two ends and a radius.
    pub shape: Vec<(Point3<f64>, Point3<f64>, f64)>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum JointKind {
    Rotating,
    Sliding,
    Fixed,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Drive {
    Active,
    Passive,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Joint {
    pub name: String,
    pub parent: LinkId,
    pub child: LinkId,
    pub kind: Learned<JointKind>,
    /// Pose of the child frame in the parent frame at joint position zero.
    pub origin: Learned<Isometry3<f64>>,
    /// Unit direction in the child frame.
    pub axis: Learned<Vector3<f64>>,
    /// Lowest and highest joint position.
    pub range: Learned<[f64; 2]>,
    pub drive: Drive,
}

/// Two links that must meet: `pose_a` on `link_a` coincides with `pose_b` on
/// `link_b`, except for rotation about the shared z axis when `hinged`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LoopClosure {
    pub link_a: LinkId,
    pub pose_a: Isometry3<f64>,
    pub link_b: LinkId,
    pub pose_b: Isometry3<f64>,
    pub hinged: bool,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Actuator {
    pub address: MotorAddress,
    pub reports_position: bool,
    pub reports_load: bool,
    pub torque_limit: Option<f64>,
    pub speed_limit: Option<f64>,
}

/// The joint that opens and closes the gripper, with its two positions.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Gripper {
    pub joint: JointId,
    pub open: f64,
    pub closed: f64,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Mechanism {
    pub links: Vec<Link>,
    pub joints: Vec<Joint>,
    pub loops: Vec<LoopClosure>,
    pub actuators: Vec<Actuator>,
    pub actuation: ActuationMap,
    /// What is not known about a motor, in words for the user. For example, a motor that
    /// moves nothing that a camera sees drives no joint.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub motor_notes: BTreeMap<MotorAddress, String>,
    pub cameras: Vec<CameraModel>,
    /// Millimeters in one length unit. Unknown until the user gives one length.
    pub millimeters_per_unit: Option<Learned<f64>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gripper: Option<Gripper>,
}

#[derive(Debug, Error, PartialEq)]
pub enum GraphError {
    #[error("joint {0} names a link that does not exist")]
    MissingLink(String),
    #[error("link {0} has more than one parent joint; use a loop closure")]
    TwoParents(String),
    #[error("the joints of link {0} form a cycle; use a loop closure")]
    Cycle(String),
    #[error("a loop closure names a link that does not exist")]
    MissingLoopLink,
    #[error("the actuation map names joint {0}, which does not exist")]
    MissingJoint(usize),
    #[error("the actuation map names motor {0}, which does not exist")]
    MissingMotor(String),
}

impl Mechanism {
    /// Joints ordered so that each parent link comes before its children.
    pub fn joints_from_root(&self) -> Result<Vec<JointId>, GraphError> {
        let mut parent_joint = vec![None; self.links.len()];
        for (index, joint) in self.joints.iter().enumerate() {
            if joint.parent.0 >= self.links.len() || joint.child.0 >= self.links.len() {
                return Err(GraphError::MissingLink(joint.name.clone()));
            }
            if parent_joint[joint.child.0].replace(index).is_some() {
                let link = &self.links[joint.child.0];
                return Err(GraphError::TwoParents(link.name.clone()));
            }
        }
        let mut reached: Vec<bool> = parent_joint.iter().map(Option::is_none).collect();
        let mut order = Vec::with_capacity(self.joints.len());
        while order.len() < self.joints.len() {
            let before = order.len();
            for (index, joint) in self.joints.iter().enumerate() {
                if reached[joint.parent.0] && !reached[joint.child.0] {
                    reached[joint.child.0] = true;
                    order.push(JointId(index));
                }
            }
            if order.len() == before {
                let stuck = reached.iter().position(|reached| !reached).unwrap_or(0);
                return Err(GraphError::Cycle(self.links[stuck].name.clone()));
            }
        }
        Ok(order)
    }

    pub fn validate(&self) -> Result<(), GraphError> {
        self.joints_from_root()?;
        let link_exists = |link: LinkId| link.0 < self.links.len();
        if !self
            .loops
            .iter()
            .all(|closure| link_exists(closure.link_a) && link_exists(closure.link_b))
        {
            return Err(GraphError::MissingLoopLink);
        }
        let offsets = self.actuation.joint_offsets.keys();
        let driven = self.actuation.terms.iter().map(|term| &term.joint);
        if let Some(joint) = offsets.chain(driven).find(|j| j.0 >= self.joints.len()) {
            return Err(GraphError::MissingJoint(joint.0));
        }
        if let Some(gripper) = self.gripper.filter(|g| g.joint.0 >= self.joints.len()) {
            return Err(GraphError::MissingJoint(gripper.joint.0));
        }
        for term in &self.actuation.terms {
            if !self.actuators.iter().any(|a| a.address == term.motor) {
                return Err(GraphError::MissingMotor(term.motor.0.clone()));
            }
        }
        Ok(())
    }
}
