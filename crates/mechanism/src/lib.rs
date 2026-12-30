//! The description of a machine, as a graph: links (rigid parts) connected by joints
//! (places where two parts move against each other), the motors that drive the joints and
//! the cameras that watch them. Every learned value carries its uncertainty.

mod actuation;
mod camera;
mod format;
mod graph;
mod kinematics;
mod learned;
mod mjcf;
mod motor_drives;
mod passive;
mod scale;
mod urdf;

pub use actuation::{ActuationMap, ActuationTerm};
pub use camera::{CameraModel, Lens};
pub use format::{FORMAT_VERSION, FormatError, from_json, to_json};
pub use graph::{
    Actuator, Drive, GraphError, Gripper, Joint, JointId, JointKind, Link, LinkId, LoopClosure,
    Mechanism, MotorAddress,
};
pub use kinematics::{joint_motion, link_poses, loop_errors};
pub use learned::{Learned, Status};
pub use mjcf::{MjcfError, to_mjcf};
pub use motor_drives::{MotorDrive, MotorDrives};
pub use passive::{passive_joints, solve_passive};
pub use scale::ScaleError;
pub use urdf::{UrdfError, to_urdf};
