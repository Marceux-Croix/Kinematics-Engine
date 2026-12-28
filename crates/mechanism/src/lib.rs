//! The mechanism graph: links joined by joints, the motors that drive them and
//! the cameras that watch them. Every learned value carries its uncertainty.

mod actuation;
mod camera;
mod format;
mod graph;
mod kinematics;
mod learned;

pub use actuation::{ActuationMap, ActuationTerm};
pub use camera::{CameraModel, Lens};
pub use format::{FORMAT_VERSION, FormatError, from_json, to_json};
pub use graph::{
    Actuator, Drive, GraphError, Joint, JointId, JointKind, Link, LinkId, LoopClosure, Mechanism,
    MotorAddress,
};
pub use kinematics::{joint_motion, link_poses, loop_errors};
pub use learned::{Learned, Status};
