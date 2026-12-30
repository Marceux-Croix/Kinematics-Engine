//! Writes a machine description as a URDF robot file (an XML format that much robot
//! software reads). URDF lengths are meters, and it cannot describe loops.

use crate::{Joint, JointKind, Link, Mechanism};
use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use std::fmt::Write;
use thiserror::Error;

/// Why a robot file cannot be written.
#[derive(Clone, Copy, Debug, Error, PartialEq, Eq)]
pub enum UrdfError {
    #[error("Give one length of the machine first. A robot file needs real sizes.")]
    NoScale,
    #[error("A robot file cannot describe a closed loop of links.")]
    Loop,
}

/// Returns the machine as the text of a URDF file. Fails when it has a closed loop or
/// its real size is not set.
pub fn to_urdf(mechanism: &Mechanism) -> Result<String, UrdfError> {
    if !mechanism.loops.is_empty() {
        return Err(UrdfError::Loop);
    }
    let scale = mechanism.millimeters_per_unit.as_ref();
    let scale = scale.ok_or(UrdfError::NoScale)?.value / 1000.0;
    let mut text = String::from("<?xml version=\"1.0\"?>\n<robot name=\"learned_arm\">\n");
    for link in &mechanism.links {
        write_link(&mut text, link, scale);
    }
    for (index, joint) in mechanism.joints.iter().enumerate() {
        write_joint(&mut text, mechanism, index, joint, scale);
    }
    text.push_str("</robot>\n");
    Ok(text)
}

/// URDF has no capsules, so each one becomes a cylinder with a ball at each end.
fn write_link(text: &mut String, link: &Link, scale: f64) {
    let _ = writeln!(text, "  <link name=\"{}\">", escape(&link.name));
    for (start, end, radius) in &link.shape {
        let along = end - start;
        let turn = UnitQuaternion::rotation_between(&Vector3::z(), &along).unwrap_or_else(|| {
            UnitQuaternion::from_scaled_axis(Vector3::x() * std::f64::consts::PI)
        });
        let middle = Point3::from((start.coords + end.coords) / 2.0);
        let radius = radius * scale;
        let length = along.norm() * scale;
        let ball = format!("<sphere radius=\"{radius:.6}\"/>");
        let tube = format!("<cylinder radius=\"{radius:.6}\" length=\"{length:.6}\"/>");
        for (place, shape) in [(middle, &tube), (*start, &ball), (*end, &ball)] {
            let pose = Isometry3::from_parts(Translation3::from(place.coords * scale), turn);
            for kind in ["visual", "collision"] {
                let origin = origin(&pose);
                let _ = writeln!(
                    text,
                    "    <{kind}>{origin}<geometry>{shape}</geometry></{kind}>"
                );
            }
        }
    }
    text.push_str("  </link>\n");
}

/// Writes the XML of one joint with its range and limits. URDF calls a turning joint
/// "revolute" and a sliding one "prismatic".
fn write_joint(text: &mut String, arm: &Mechanism, index: usize, joint: &Joint, scale: f64) {
    let kind = match joint.kind.value {
        JointKind::Rotating => "revolute",
        JointKind::Sliding => "prismatic",
        JointKind::Fixed => "fixed",
    };
    let slides = joint.kind.value == JointKind::Sliding;
    let [low, high] = joint
        .range
        .value
        .map(|end| if slides { end * scale } else { end });
    let mut pose = joint.origin.value;
    pose.translation.vector *= scale;
    let name = |link: usize| escape(&arm.links[link].name);
    let axis = joint.axis.value;
    let _ = writeln!(
        text,
        "  <joint name=\"{}\" type=\"{kind}\">\n    {}\n    <parent link=\"{}\"/>\n    \
         <child link=\"{}\"/>\n    <axis xyz=\"{:.6} {:.6} {:.6}\"/>",
        escape(&joint.name),
        origin(&pose),
        name(joint.parent.0),
        name(joint.child.0),
        axis.x,
        axis.y,
        axis.z,
    );
    let [effort, speed] = joint_limits(arm, index, if slides { scale } else { 1.0 });
    let _ = writeln!(
        text,
        "    <limit lower=\"{low:.6}\" upper=\"{high:.6}\" effort=\"{effort}\" \
         velocity=\"{speed}\"/>\n  </joint>"
    );
}

/// Force or torque and speed of a joint: what its strongest motor gives through its ratio.
/// `unit` is the size of one unit of the joint in the file.
fn joint_limits(arm: &Mechanism, index: usize, unit: f64) -> [f64; 2] {
    let terms = arm.actuation.terms.iter();
    let terms = terms.filter(|term| term.joint.0 == index && term.ratio != 0.0);
    let limits = terms.filter_map(|term| {
        let motor = arm.actuators.iter().find(|a| a.address == term.motor)?;
        let ratio = term.ratio.abs() * unit;
        let speed = motor.speed_limit.map_or(1.0, |speed| speed * ratio);
        Some([motor.torque_limit.unwrap_or(0.0) / ratio, speed])
    });
    limits
        .max_by(|a, b| a[0].total_cmp(&b[0]))
        .unwrap_or([0.0, 1.0])
}

/// Returns the URDF `origin` element of a pose. URDF gives a rotation as three angles
/// (roll, pitch, yaw) about the fixed x, y and z axes, in this order.
fn origin(pose: &Isometry3<f64>) -> String {
    let t = pose.translation.vector;
    let (roll, pitch, yaw) = pose.rotation.euler_angles();
    format!(
        "<origin xyz=\"{:.6} {:.6} {:.6}\" rpy=\"{roll:.6} {pitch:.6} {yaw:.6}\"/>",
        t.x, t.y, t.z
    )
}

/// Replaces the characters that have a special meaning in XML.
fn escape(name: &str) -> String {
    name.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}
