//! Writes a machine description as a MuJoCo model (MJCF, the file format of the MuJoCo
//! physics simulator). Lengths are meters. Unlike a URDF robot file it can hold closed
//! loops and motors that move more than one joint. Only parts with a solid shape have contact.
//! The simple bars of the other parts are too rough for it.

mod drive;
mod solid;

use crate::{Joint, JointKind, Learned, Link, LinkId, LoopClosure, Mechanism};
use nalgebra::{Isometry3, Translation3, Vector3};
use std::fmt::Write;
use thiserror::Error;

/// Why a model file cannot be written.
#[derive(Clone, Copy, Debug, Error, PartialEq, Eq)]
pub enum MjcfError {
    #[error("Give one length of the machine first. A model file needs real sizes.")]
    NoScale,
}

/// Distance between the two points that hold a hinge closure in line, in meters.
const HINGE: f64 = 0.02;

/// Returns the machine as the text of a MuJoCo model file. Fails with `NoScale` when
/// the real size is not set yet.
pub fn to_mjcf(mechanism: &Mechanism) -> Result<String, MjcfError> {
    let scale = mechanism.millimeters_per_unit.as_ref();
    let scale = scale.ok_or(MjcfError::NoScale)?.value / 1000.0;
    let mut text = format!(
        "<mujoco model=\"learned_machine\">\n  <compiler angle=\"radian\"/>\n  \
         <option integrator=\"implicitfast\" timestep=\"0.001\"/>\n  \
         <!-- Only geoms of the class contact take part in contact. -->\n  \
         <default>\n    <geom type=\"capsule\" contype=\"0\" conaffinity=\"0\"/>\n    \
         <joint damping=\"0.05\"/>\n    \
         <equality solref=\"0.002 1\" solimp=\"0.999 0.9999 0.0001\"/>\n{}  \
         </default>\n",
        solid::CLASSES
    );
    solid::write_meshes(&mut text, mechanism, scale);
    text.push_str("  <worldbody>\n");
    let writer = Writer { mechanism, scale };
    let has_parent = |link: usize| mechanism.joints.iter().any(|j| j.child.0 == link);
    for link in (0..mechanism.links.len()).filter(|&link| !has_parent(link)) {
        writer.body(&mut text, LinkId(link), None, 2);
    }
    drive::write_rotors(&mut text, mechanism);
    text.push_str("  </worldbody>\n");
    solid::write_exclusions(&mut text, mechanism);
    writer.equalities(&mut text);
    drive::write(&mut text, mechanism, scale);
    text.push_str("</mujoco>\n");
    Ok(text)
}

/// What all parts of the XML need: the machine and the meters in one length unit.
struct Writer<'a> {
    mechanism: &'a Mechanism,
    scale: f64,
}

impl Writer<'_> {
    /// Writes one link as an XML body, then, nested inside it, every link that hangs on it.
    /// `joint` is the joint to the parent, or `None` for a link without a parent.
    fn body(&self, text: &mut String, link: LinkId, joint: Option<&Joint>, depth: usize) {
        let body = &self.mechanism.links[link.0];
        let indent = "  ".repeat(depth);
        let pose = joint.map_or(Isometry3::identity(), |joint| joint.origin.value);
        let _ = writeln!(
            text,
            "{indent}<body name=\"{}\" {}>",
            link_name(self.mechanism, link),
            self.place(&pose)
        );
        if let Some(joint) = joint {
            self.joint(text, joint, &indent);
        }
        self.shapes(text, link, body, joint.is_some(), &indent);
        let closures = self.mechanism.loops.iter().enumerate();
        for (number, closure) in closures {
            self.sites(text, link, number, closure, &indent);
        }
        for joint in self.mechanism.joints.iter().filter(|j| j.parent == link) {
            self.body(text, joint.child, Some(joint), depth + 1);
        }
        let _ = writeln!(text, "{indent}</body>");
    }

    /// Writes the XML of one joint, with a comment for each value that is not known.
    /// A fixed joint writes no element.
    fn joint(&self, text: &mut String, joint: &Joint, indent: &str) {
        unknown(text, indent, "kind", &joint.kind);
        unknown(text, indent, "place", &joint.origin);
        unknown(text, indent, "axis", &joint.axis);
        unknown(text, indent, "range", &joint.range);
        let kind = match joint.kind.value {
            JointKind::Rotating => "hinge",
            JointKind::Sliding => "slide",
            // A body without a joint is fixed to its parent.
            JointKind::Fixed => return,
        };
        let unit = self.unit(joint);
        let axis = joint.axis.value;
        let _ = write!(
            text,
            "{indent}  <joint name=\"{}\" type=\"{kind}\" axis=\"{}\"",
            escape(&joint.name),
            numbers(&[axis.x, axis.y, axis.z])
        );
        if joint.range.is_known() {
            let range = joint.range.value.map(|end| end * unit);
            let _ = write!(text, " limited=\"true\" range=\"{}\"", numbers(&range));
        }
        text.push_str("/>\n");
    }

    /// Meters for one unit of a sliding joint, and 1 for a turning one.
    fn unit(&self, joint: &Joint) -> f64 {
        match joint.kind.value {
            JointKind::Sliding => self.scale,
            _ => 1.0,
        }
    }

    /// Writes the capsules of a link as XML geoms (shapes). A moving link with no usable
    /// shape gets a very small mass instead, because MuJoCo needs a mass to move a body.
    fn shapes(&self, text: &mut String, link: LinkId, body: &Link, moves: bool, indent: &str) {
        let mut solid = false;
        let (capsules, class) = match solid::body(self.mechanism, link.0) {
            Some(found) => {
                let name = link_name(self.mechanism, link);
                let _ = writeln!(text, "{indent}  <geom class=\"look\" mesh=\"{name}\"/>");
                (&found.capsules, "class=\"contact\" ")
            }
            None => (&body.shape, ""),
        };
        for (start, end, radius) in capsules {
            let [start, end] = [start, end].map(|p| p.coords * self.scale);
            let radius = radius * self.scale;
            if radius <= 0.0 {
                continue;
            }
            solid = true;
            if (end - start).norm() < 1e-6 {
                let _ = writeln!(
                    text,
                    "{indent}  <geom {class}type=\"sphere\" pos=\"{}\" size=\"{radius:.6}\"/>",
                    numbers(start.as_slice())
                );
            } else {
                let _ = writeln!(
                    text,
                    "{indent}  <geom {class}fromto=\"{} {}\" size=\"{radius:.6}\"/>",
                    numbers(start.as_slice()),
                    numbers(end.as_slice())
                );
            }
        }
        if let Some(weight) = &body.weight {
            let (center, mass, [xx, xy, xz, yy, yz, zz]) = weight.numbers(self.scale);
            let _ = writeln!(
                text,
                "{indent}  <!-- {} -->\n{indent}  <inertial pos=\"{}\" mass=\"{mass:.6}\" \
                 fullinertia=\"{xx:.9} {yy:.9} {zz:.9} {xy:.9} {xz:.9} {yz:.9}\"/>",
                weight.remark(),
                numbers(&center)
            );
        } else if !solid && moves {
            let _ = writeln!(
                text,
                "{indent}  <!-- unknown: shape and mass of {} -->",
                comment(&link_name(self.mechanism, link))
            );
            let _ = writeln!(text, "{indent}  {}", drive::SMALL_MASS);
        }
    }

    /// The points of a loop closure that lie on this link.
    fn sites(
        &self,
        text: &mut String,
        link: LinkId,
        number: usize,
        closure: &LoopClosure,
        indent: &str,
    ) {
        for (side, on, pose) in [
            ("a", closure.link_a, closure.pose_a),
            ("b", closure.link_b, closure.pose_b),
        ] {
            if on != link {
                continue;
            }
            let _ = writeln!(
                text,
                "{indent}  <site name=\"loop {number} {side}\" {}/>",
                self.place(&pose)
            );
            if closure.hinged {
                // A second point on the hinge line keeps the two axes in line.
                let along = pose * Translation3::from(Vector3::z() * (HINGE / self.scale));
                let _ = writeln!(
                    text,
                    "{indent}  <site name=\"loop {number} {side} axis\" {}/>",
                    self.place(&along)
                );
            }
        }
    }

    /// Writes the constraints that MuJoCo must hold: the loop closures and the ties of
    /// joints to motors. Writes nothing when there are none.
    fn equalities(&self, text: &mut String) {
        let loops = &self.mechanism.loops;
        let ties = drive::ties(self.mechanism, self.scale);
        if loops.is_empty() && ties.is_empty() {
            return;
        }
        text.push_str("  <equality>\n");
        for (number, closure) in loops.iter().enumerate() {
            let pair = |element: &str, end: &str| {
                format!(
                    "    <{element} site1=\"loop {number} a{end}\" site2=\"loop {number} b{end}\"/>\n"
                )
            };
            if closure.hinged {
                text.push_str(&pair("connect", ""));
                text.push_str(&pair("connect", " axis"));
            } else {
                text.push_str(&pair("weld", ""));
            }
        }
        text.push_str(&ties);
        text.push_str("  </equality>\n");
    }

    /// Returns the XML attributes for a pose: position in meters and the rotation as a
    /// quaternion (four numbers that give an orientation), w first.
    fn place(&self, pose: &Isometry3<f64>) -> String {
        let t = pose.translation.vector * self.scale;
        let q = pose.rotation;
        format!(
            "pos=\"{}\" quat=\"{}\"",
            numbers(t.as_slice()),
            numbers(&[q.w, q.i, q.j, q.k])
        )
    }
}

/// Writes an XML comment with the reason when a value is not known.
fn unknown<T>(text: &mut String, indent: &str, what: &str, value: &Learned<T>) {
    if !value.is_known() {
        let reason = value.reason.as_deref().unwrap_or("not learned");
        let _ = writeln!(
            text,
            "{indent}  <!-- unknown: {what}: {} -->",
            comment(reason)
        );
    }
}

/// A comment may not hold two dashes in a row.
fn comment(words: &str) -> String {
    let mut words = words.to_string();
    while words.contains("--") {
        words = words.replace("--", "-");
    }
    words
}

/// The name of a link, with its number when another link has the same one.
fn link_name(mechanism: &Mechanism, link: LinkId) -> String {
    let name = &mechanism.links[link.0].name;
    let taken = mechanism.links.iter().filter(|l| l.name == *name).count() > 1;
    if taken {
        escape(&format!("{name} ({})", link.0))
    } else {
        escape(name)
    }
}

/// Joins the numbers with spaces, with 9 digits after the point.
fn numbers(values: &[f64]) -> String {
    let words: Vec<String> = values.iter().map(|value| format!("{value:.9}")).collect();
    words.join(" ")
}

/// Replaces the characters that have a special meaning in XML.
fn escape(name: &str) -> String {
    name.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}
