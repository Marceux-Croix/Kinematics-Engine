//! Link poses from joint positions, for any graph.

use crate::graph::{GraphError, Joint, JointKind, Mechanism};
use nalgebra::{Isometry3, Translation3, Unit, UnitQuaternion, Vector6};

/// Motion of the child link relative to its zero pose.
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

/// Pose of every link in the root frame. `positions` has one entry per joint.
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

/// For each loop, the translation and rotation that keep it from closing.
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
