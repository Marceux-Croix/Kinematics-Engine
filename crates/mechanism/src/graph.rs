//! The types of the machine graph: links as nodes and joints as edges, with loop
//! closures (parts joined in a ring), motors and cameras.

use crate::{
    actuation::ActuationMap, body::Body, camera::CameraModel, learned::Learned, weight::Weight,
};
use nalgebra::{Isometry3, Point3, Vector3};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use thiserror::Error;

/// Index of a link in `Mechanism::links`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(transparent)]
pub struct LinkId(pub usize);

/// Index of a joint in `Mechanism::joints`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(transparent)]
pub struct JointId(pub usize);

/// An address that only the motor backend understands.
#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(transparent)]
pub struct MotorAddress(pub String);

/// One rigid part of the machine.
/// A link "frame" is its own coordinate system, which moves with the link.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Link {
    pub name: String,
    /// Tracked surface points in the link frame.
    pub points: Vec<Learned<Point3<f64>>>,
    /// Capsules (cylinders with round ends) for collision checks and display: each is two
    /// end points in the link frame and a radius.
    pub shape: Vec<(Point3<f64>, Point3<f64>, f64)>,
    /// The solid shape from the pictures. `None` when it is not known.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub body: Option<Body>,
    /// The estimated weight. `None` when it was not measured.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub weight: Option<Weight>,
}

/// How a joint lets its child link move.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum JointKind {
    /// The child turns about the axis. Positions are in radians.
    Rotating,
    /// The child slides along the axis. Positions are in length units of the model.
    Sliding,
    /// The child does not move against its parent.
    Fixed,
}

/// Whether a motor moves a joint.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Drive {
    /// A motor drives the joint.
    Active,
    /// No motor drives the joint. It follows the others, for example in a closed loop.
    Passive,
}

/// A connection that lets the child link move against the parent link.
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

/// One motor of the machine and what it can do.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Actuator {
    pub address: MotorAddress,
    /// Whether the motor can be asked where it is.
    pub reports_position: bool,
    /// Whether the motor reports how hard it works.
    pub reports_load: bool,
    /// Most torque (turning force) the motor may use. `None` if not known.
    /// The unit is that of the motor backend; the MuJoCo export reads newton meters.
    pub torque_limit: Option<f64>,
    /// Top speed of the motor, in motor units for each second. `None` if not known.
    pub speed_limit: Option<f64>,
}

/// The joint that opens and closes the gripper, with its two positions.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Gripper {
    pub joint: JointId,
    /// The position of `joint` with the gripper open.
    pub open: f64,
    pub closed: f64,
}

/// Everything that is known about one machine: its parts, motors and cameras.
/// Lengths are in the model's own length unit until `millimeters_per_unit` is set.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Mechanism {
    /// All links. A `LinkId` is an index into this list.
    pub links: Vec<Link>,
    /// All joints. A `JointId` is an index into this list.
    pub joints: Vec<Joint>,
    /// Pairs of links that must meet, which closes a ring of parts.
    pub loops: Vec<LoopClosure>,
    /// All motors.
    pub actuators: Vec<Actuator>,
    /// How motor positions give joint positions.
    pub actuation: ActuationMap,
    /// What is not known about a motor, in words for the user. For example, a motor that
    /// moves nothing that a camera sees drives no joint.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub motor_notes: BTreeMap<MotorAddress, String>,
    pub cameras: Vec<CameraModel>,
    /// Millimeters in one length unit. Unknown until the user gives one length.
    pub millimeters_per_unit: Option<Learned<f64>>,
    /// The joint that works as a gripper. `None` if none is known.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gripper: Option<Gripper>,
}

/// Why a machine graph is not consistent.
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
    #[error("the solid shape of link {0} is damaged")]
    DamagedBody(String),
    #[error("the weight of link {0} is damaged")]
    DamagedWeight(String),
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

    /// Checks that every name and index in the description points to something that
    /// exists, that the joints form trees (no link has two parents, no cycle), and that the
    /// solid shapes and the weights are whole.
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
        let damaged = |link: &&Link| link.body.as_ref().is_some_and(|body| !body.is_valid());
        if let Some(link) = self.links.iter().find(damaged) {
            return Err(GraphError::DamagedBody(link.name.clone()));
        }
        let damaged = |link: &&Link| link.weight.as_ref().is_some_and(|w| !w.is_valid());
        if let Some(link) = self.links.iter().find(damaged) {
            return Err(GraphError::DamagedWeight(link.name.clone()));
        }
        for term in &self.actuation.terms {
            if !self.actuators.iter().any(|a| a.address == term.motor) {
                return Err(GraphError::MissingMotor(term.motor.0.clone()));
            }
        }
        Ok(())
    }
}
