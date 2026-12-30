//! Writes the solid shapes for MuJoCo: a mesh to look at, capsules for contact, and the pairs
//! of parts that must not push each other apart.

use super::{link_name, numbers};
use crate::{
    Body, LinkId, Mechanism,
    closeness::{segment_distance, usual_positions},
    kinematics::link_poses,
    passive::solve_passive,
};
use nalgebra::Point3;
use std::fmt::Write;

/// Settings for the shapes of parts with a solid shape. Only their capsules take part in
/// contact. In the MuJoCo viewer the capsules are hidden, and the key 3 shows them. The mass
/// comes from the mesh, because the capsules overlap and would count the same material twice.
pub(super) const CLASSES: &str = "    <default class=\"look\">\n      \
     <geom type=\"mesh\" group=\"2\"/>\n    </default>\n    \
     <default class=\"contact\">\n      \
     <geom contype=\"1\" conaffinity=\"1\" group=\"3\" mass=\"0\"/>\n    </default>\n";

/// The solid shape of a link, when it can take part in contact.
pub(super) fn body(mechanism: &Mechanism, link: usize) -> Option<&Body> {
    let body = mechanism.links[link].body.as_ref();
    body.filter(|body| !body.triangles.is_empty() && !body.capsules.is_empty())
}

/// Writes the surface of each solid shape, in meters. Writes nothing when there is none.
pub(super) fn write_meshes(text: &mut String, mechanism: &Mechanism, scale: f64) {
    let links = 0..mechanism.links.len();
    let bodies: Vec<_> = links
        .filter_map(|link| Some((link, body(mechanism, link)?)))
        .collect();
    if bodies.is_empty() {
        return;
    }
    text.push_str("  <asset>\n");
    for (link, body) in bodies {
        let corners = body.corners.iter().flat_map(|corner| corner.iter());
        let corners: Vec<f64> = corners.map(|value| value * scale).collect();
        let faces = body.triangles.iter().flatten();
        let faces: Vec<String> = faces.map(usize::to_string).collect();
        let _ = writeln!(
            text,
            "    <mesh name=\"{}\" vertex=\"{}\" face=\"{}\"/>",
            link_name(mechanism, LinkId(link)),
            numbers(&corners),
            faces.join(" ")
        );
    }
    text.push_str("  </asset>\n");
}

/// Writes the pairs of parts that have no contact with each other: parts that share a joint or
/// a pin, and parts whose capsules overlap where the machine has surely been. A shape is a
/// little too large, so without this, MuJoCo would push such parts apart.
pub(super) fn write_exclusions(text: &mut String, mechanism: &Mechanism) {
    let pairs = overlapping(mechanism);
    if pairs.is_empty() {
        return;
    }
    text.push_str("  <contact>\n");
    for pair in pairs {
        let [one, other] = pair.map(|link| link_name(mechanism, LinkId(link)));
        let _ = writeln!(text, "    <exclude body1=\"{one}\" body2=\"{other}\"/>");
    }
    text.push_str("  </contact>\n");
}

fn overlapping(mechanism: &Mechanism) -> Vec<[usize; 2]> {
    let links = 0..mechanism.links.len();
    let solid: Vec<_> = links
        .filter_map(|link| Some((link, body(mechanism, link)?)))
        .collect();
    let poses: Vec<_> = usual_positions(mechanism)
        .iter()
        .filter_map(|at| link_poses(mechanism, &solve_passive(mechanism, at)).ok())
        .collect();
    let joined = |a: usize, b: usize| {
        let joints = mechanism.joints.iter().map(|j| [j.parent.0, j.child.0]);
        let pins = mechanism.loops.iter().map(|c| [c.link_a.0, c.link_b.0]);
        let mut both = joints.chain(pins);
        both.any(|ends| ends == [a, b] || ends == [b, a])
    };
    let mut pairs = vec![];
    for (index, (a, one)) in solid.iter().enumerate() {
        for (b, other) in &solid[index + 1..] {
            let overlap = poses.iter().any(|poses| {
                let to_a = poses[*a].inv_mul(&poses[*b]);
                let mut other = other.capsules.iter();
                other.any(|(start, end, radius)| {
                    touches(&one.capsules, &(to_a * start, to_a * end, *radius))
                })
            });
            if joined(*a, *b) || overlap {
                pairs.push([*a, *b]);
            }
        }
    }
    pairs
}

fn touches(
    capsules: &[(Point3<f64>, Point3<f64>, f64)],
    (start, end, radius): &(Point3<f64>, Point3<f64>, f64),
) -> bool {
    capsules
        .iter()
        .any(|(a, b, own)| segment_distance([a, b], [start, end]) <= own + radius)
}
