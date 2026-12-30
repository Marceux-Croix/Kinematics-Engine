//! Kinematics: calculates where every link is from the joint positions. A "pose" is a
//! position together with an orientation.

use crate::graph::{GraphError, Joint, JointKind, Mechanism};
use nalgebra::{Isometry3, Translation3, Unit, UnitQuaternion, Vector6};

/// Returns how the child link moves from its zero pose when the joint is at `position`
/// (radians for a turning joint, length units for a sliding one).
pub fn joint_motion(joint: &Joint, position: f64) -> Isometry3<f64> {
    let axis = joint.axis.value;
    match joint.kind.value {
        JointKind::Rotating => Isometry3::from_parts(
            Translation3::identity(),
            UnitQuaternion::from_axis_angle(&Unit::new_normalize(axis), position),
        ),
        JointKind::Sliding => Isometry3::from_parts(
            (axis.normalize() * position).into(),
            UnitQuaternion::identity(),
        ),
        JointKind::Fixed => Isometry3::identity(),
    }
}

/// Returns the pose of every link in the root frame (the fixed coordinate system of the
/// machine). `positions` has one entry per joint. Fails when the graph is not valid.
pub fn link_poses(
    mechanism: &Mechanism,
    positions: &[f64],
) -> Result<Vec<Isometry3<f64>>, GraphError> {
    let mut poses = vec![Isometry3::identity(); mechanism.links.len()];
    for id in mechanism.joints_from_root()? {
        let joint = &mechanism.joints[id.0];
        poses[joint.child.0] =
            poses[joint.parent.0] * joint.origin.value * joint_motion(joint, positions[id.0]);
    }
    Ok(poses)
}

/// Returns, for each loop closure, how far it is from closing at these link poses: three
/// numbers of shift, then three of rotation (axis times angle, in radians). All zero
/// means closed. A hinged closure ignores rotation about its z axis.
pub fn loop_errors(mechanism: &Mechanism, poses: &[Isometry3<f64>]) -> Vec<Vector6<f64>> {
    mechanism
        .loops
        .iter()
        .map(|closure| {
            let a = poses[closure.link_a.0] * closure.pose_a;
            let b = poses[closure.link_b.0] * closure.pose_b;
            let gap = a.inv_mul(&b);
            let mut turn = gap.rotation.scaled_axis();
            if closure.hinged {
                turn.z = 0.0;
            }
            let shift = gap.translation.vector;
            Vector6::new(shift.x, shift.y, shift.z, turn.x, turn.y, turn.z)
        })
        .collect()
}
