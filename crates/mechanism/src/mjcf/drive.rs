//! The motors of a MuJoCo model: one actuator (the model's motor) for each motor, whose
//! control value is the motor's position.
//!
//! A motor turns its first joint itself, and `equality/joint` constraints tie its further
//! joints to that one. Where several motors move one joint, each of them gets a rotor (a
//! small extra body that only turns) of its own, and a fixed tendon (a weighted sum of
//! joint positions) adds them up.

use super::{comment, escape, numbers};
use crate::{ActuationTerm, JointId, JointKind, Mechanism, MotorAddress};
use std::fmt::Write;

/// Mass for a body that has no shape.
pub(super) const SMALL_MASS: &str =
    "<inertial pos=\"0 0 0\" mass=\"0.001\" diaginertia=\"0.000001 0.000001 0.000001\"/>";

/// Stiffness and damping at a turning joint, in newton meters for each radian, and at
/// a sliding one, in newtons for each meter.
const TURNING: [f64; 2] = [5.0, 0.2];
const SLIDING: [f64; 2] = [300.0, 5.0];

/// The motor-to-joint terms that have an effect (ratio not zero).
fn terms(mechanism: &Mechanism) -> impl Iterator<Item = &ActuationTerm> {
    mechanism
        .actuation
        .terms
        .iter()
        .filter(|term| term.ratio != 0.0)
}

/// The terms of all motors that move `joint`.
fn motors_of(mechanism: &Mechanism, joint: JointId) -> impl Iterator<Item = &ActuationTerm> {
    terms(mechanism).filter(move |term| term.joint == joint)
}

/// The terms of all joints that `motor` moves.
fn joints_of<'a>(
    mechanism: &'a Mechanism,
    motor: &'a MotorAddress,
) -> impl Iterator<Item = &'a ActuationTerm> {
    terms(mechanism).filter(move |term| term.motor == *motor)
}

/// Whether the motor needs a rotor: it shares a joint with another motor, or it moves
/// no joint.
fn has_rotor(mechanism: &Mechanism, motor: &MotorAddress) -> bool {
    let shares = |term: &ActuationTerm| motors_of(mechanism, term.joint).count() > 1;
    let mut own = joints_of(mechanism, motor).peekable();
    own.peek().is_none() || own.any(shares)
}

/// Whether a tendon adds up the motors of a joint.
fn is_summed(mechanism: &Mechanism, joint: JointId) -> bool {
    motors_of(mechanism, joint).any(|term| has_rotor(mechanism, &term.motor))
}

/// Name of the rotor of a motor in the model file.
fn rotor(motor: &MotorAddress) -> String {
    format!("motor {}", escape(&motor.0))
}

/// Meters for one unit of a sliding joint, 1 for a turning one.
fn unit(mechanism: &Mechanism, joint: JointId, scale: f64) -> f64 {
    match mechanism.joints[joint.0].kind.value {
        JointKind::Sliding => scale,
        _ => 1.0,
    }
}

/// Position of the joint when its motors are at zero.
fn offset(mechanism: &Mechanism, joint: JointId) -> f64 {
    let offsets = &mechanism.actuation.joint_offsets;
    offsets.get(&joint).copied().unwrap_or(0.0)
}

/// Name of the joint, safe for XML.
fn joint_name(mechanism: &Mechanism, joint: JointId) -> String {
    escape(&mechanism.joints[joint.0].name)
}

/// Writes a body with one joint for each motor that needs a rotor.
pub(super) fn write_rotors(text: &mut String, mechanism: &Mechanism) {
    for actuator in &mechanism.actuators {
        let motor = &actuator.address;
        if !has_rotor(mechanism, motor) {
            continue;
        }
        if joints_of(mechanism, motor).next().is_none() {
            let _ = writeln!(
                text,
                "    <!-- unknown: what motor {} moves: nothing that was seen -->",
                comment(&escape(&motor.0))
            );
        }
        let name = rotor(motor);
        let _ = writeln!(
            text,
            "    <body name=\"{name}\">\n      <joint name=\"{name}\" type=\"hinge\"/>\n      \
             {SMALL_MASS}\n    </body>"
        );
    }
}

/// The equalities that tie joints to their motors.
pub(super) fn ties(mechanism: &Mechanism, scale: f64) -> String {
    let mut text = String::new();
    for actuator in &mechanism.actuators {
        let motor = &actuator.address;
        if has_rotor(mechanism, motor) {
            continue;
        }
        let mut own = joints_of(mechanism, motor);
        let Some(lead) = own.next() else { continue };
        for follower in own {
            // q2 = o2 + r2 / r1 (q1 - o1), in the units of the model file.
            let [u1, u2] = [lead, follower].map(|t| unit(mechanism, t.joint, scale));
            let [o1, o2] = [lead, follower].map(|t| offset(mechanism, t.joint));
            let slope = follower.ratio / lead.ratio;
            let line = [u2 * (o2 - slope * o1), slope * u2 / u1];
            let _ = writeln!(
                text,
                "    <joint joint1=\"{}\" joint2=\"{}\" polycoef=\"{} 0 0 0\"/>",
                joint_name(mechanism, follower.joint),
                joint_name(mechanism, lead.joint),
                numbers(&line)
            );
        }
    }
    for index in 0..mechanism.joints.len() {
        let joint = JointId(index);
        if is_summed(mechanism, joint) {
            let value = offset(mechanism, joint) * unit(mechanism, joint, scale);
            let _ = writeln!(
                text,
                "    <tendon tendon1=\"sum {index}\" polycoef=\"{} 0 0 0 0\"/>",
                numbers(&[value])
            );
        }
    }
    text
}

/// Writes the tendons and the actuators. Each actuator is a position controller, set so
/// that its control value is the motor position.
pub(super) fn write(text: &mut String, mechanism: &Mechanism, scale: f64) {
    let summed: Vec<JointId> = (0..mechanism.joints.len())
        .map(JointId)
        .filter(|&joint| is_summed(mechanism, joint))
        .collect();
    if !summed.is_empty() {
        text.push_str("  <tendon>\n");
        for &joint in &summed {
            // The joint less what its motors put on it stays at its offset.
            let unit = unit(mechanism, joint, scale);
            let _ = writeln!(
                text,
                "    <fixed name=\"sum {}\">\n      <joint joint=\"{}\" coef=\"1\"/>",
                joint.0,
                joint_name(mechanism, joint)
            );
            for term in motors_of(mechanism, joint) {
                let _ = writeln!(
                    text,
                    "      <joint joint=\"{}\" coef=\"{}\"/>",
                    rotor(&term.motor),
                    numbers(&[-term.ratio * unit])
                );
            }
            text.push_str("    </fixed>\n");
        }
        text.push_str("  </tendon>\n");
    }
    text.push_str("  <actuator>\n");
    for actuator in &mechanism.actuators {
        let motor = &actuator.address;
        let name = escape(&motor.0);
        if has_rotor(mechanism, motor) {
            let [stiffness, damping] = TURNING;
            let _ = writeln!(
                text,
                "    <position name=\"{name}\" joint=\"{}\" kp=\"{stiffness}\" kv=\"{damping}\"/>",
                rotor(motor)
            );
            continue;
        }
        let Some(lead) = joints_of(mechanism, motor).next() else {
            continue;
        };
        // The length of the actuator is q / (r u), which is the motor's position
        // plus o / r. The constant term of the bias takes that offset back.
        let unit = unit(mechanism, lead.joint, scale);
        let at_joint = match mechanism.joints[lead.joint.0].kind.value {
            JointKind::Sliding => SLIDING,
            _ => TURNING,
        };
        let size = lead.ratio * unit;
        let [kp, kv] = at_joint.map(|value| value * size * size);
        let shift = offset(mechanism, lead.joint) / lead.ratio;
        let _ = writeln!(
            text,
            "    <general name=\"{name}\" joint=\"{}\" gear=\"{}\" gainprm=\"{}\" \
             biastype=\"affine\" biasprm=\"{}\"/>",
            joint_name(mechanism, lead.joint),
            numbers(&[1.0 / size]),
            numbers(&[kp]),
            numbers(&[kp * shift, -kp, -kv])
        );
    }
    text.push_str("  </actuator>\n");
}
