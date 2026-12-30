//! Simple solids as triangles, with the small things that real parts have on their
//! surface: screws, labels, seams and print lines. They are not added to help tracking.

use crate::Facet;
use nalgebra::{Isometry3, Point3, Vector3};
use rand::{RngExt, rngs::StdRng};
use std::f32::consts::TAU;

/// Red, green and blue, each from 0 to 1.
pub(crate) type Color = [f32; 3];

pub(crate) const DARK: Color = [0.10, 0.11, 0.12];
pub(crate) const METAL: Color = [0.55, 0.56, 0.58];
pub(crate) const PAPER: Color = [0.82, 0.80, 0.72];

/// Thickness of a label, a seam or a screw head over its face.
const RAISED: f32 = 0.0008;

/// A block between two opposite corners.
pub(crate) fn block(low: [f32; 3], high: [f32; 3], color: Color) -> Vec<Facet> {
    let corner = |bits: usize| {
        Point3::from([0, 1, 2].map(|axis| {
            if bits >> axis & 1 == 0 {
                low[axis]
            } else {
                high[axis]
            }
        }))
    };
    let mut facets = vec![];
    for axis in 0..3 {
        let (u, v) = (1 << ((axis + 1) % 3), 1 << ((axis + 2) % 3));
        for side in [0, 1 << axis] {
            let mut normal = Vector3::zeros();
            normal[axis] = if side == 0 { -1.0 } else { 1.0 };
            for middle in [u, v] {
                facets.push(Facet {
                    corners: [side, side + middle, side + u + v].map(corner),
                    normals: [normal; 3],
                    color,
                });
            }
        }
    }
    facets
}

/// A round bar along `axis` (0, 1 or 2) from `from` to `to`, about a line through
/// `center`.
pub(crate) fn cylinder(
    center: [f32; 3],
    axis: usize,
    [from, to]: [f32; 2],
    radius: f32,
    color: Color,
) -> Vec<Facet> {
    const SIDES: usize = 24;
    let place = |along: f32, across: Vector3<f32>| {
        let mut point = Point3::from(center) + across * radius;
        point[axis] = along;
        point
    };
    let out = |side: usize| {
        let angle = TAU * side as f32 / SIDES as f32;
        let mut across = Vector3::zeros();
        across[(axis + 1) % 3] = angle.cos();
        across[(axis + 2) % 3] = angle.sin();
        across
    };
    let mut along = Vector3::zeros();
    along[axis] = 1.0;
    let mut facets = vec![];
    for side in 0..SIDES {
        let (a, b) = (out(side), out(side + 1));
        for (corners, normals) in [
            ([place(from, a), place(from, b), place(to, b)], [a, b, b]),
            ([place(from, a), place(to, b), place(to, a)], [a, b, a]),
        ] {
            facets.push(Facet {
                corners,
                normals,
                color,
            });
        }
        for (end, normal) in [(from, -along), (to, along)] {
            let middle = place(end, Vector3::zeros());
            facets.push(Facet {
                corners: [middle, place(end, a), place(end, b)],
                normals: [normal; 3],
                color,
            });
        }
    }
    facets
}

/// Moves a shape.
pub(crate) fn placed(mut facets: Vec<Facet>, to: &Isometry3<f64>) -> Vec<Facet> {
    let to: Isometry3<f32> = to.cast();
    for facet in &mut facets {
        facet.corners = facet.corners.map(|corner| to * corner);
        facet.normals = facet.normals.map(|normal| to * normal);
    }
    facets
}

/// A block with screws, a label, a seam and print lines on each face that is large
/// enough to have them. `rng` puts them in different places on each part.
pub(crate) fn dressed_block(
    low: [f32; 3],
    high: [f32; 3],
    color: Color,
    rng: &mut StdRng,
) -> Vec<Facet> {
    let mut facets = block(low, high, color);
    for normal in 0..3 {
        let (u, v) = ((normal + 1) % 3, (normal + 2) % 3);
        let size = [high[u] - low[u], high[v] - low[v]];
        if size[0].min(size[1]) < 0.008 {
            continue;
        }
        for (face, out) in [(low[normal], -RAISED), (high[normal], RAISED)] {
            // A thin slab on the face, from shares of its two sides.
            let mut slab = |from: [f32; 2], wide: [f32; 2], color: Color| {
                let mut a = [0.0; 3];
                let mut b = [0.0; 3];
                for (side, axis) in [u, v].into_iter().enumerate() {
                    a[axis] = low[axis] + from[side] * size[side];
                    b[axis] = a[axis] + wide[side] * size[side];
                }
                a[normal] = face.min(face + out);
                b[normal] = face.max(face + out);
                facets.extend(block(a, b, color));
            };
            let at = [rng.random_range(0.1..0.6), rng.random_range(0.1..0.5)];
            slab(at, [0.3, 0.35], PAPER);
            for line in 0..3 {
                let row = at[1] + 0.07 + 0.09 * line as f32;
                let length = rng.random_range(0.1..0.26);
                slab([at[0] + 0.02, row], [length, 0.04], DARK);
            }
            let seam = rng.random_range(0.65..0.85);
            slab([seam, 0.05], [0.02, 0.9], shaded(color));
            let screw = 0.0025_f32.min(size[0].min(size[1]) / 8.0);
            for corner in 0..4 {
                let inset = |side: usize, axis: usize| {
                    let edge = 2.0 * screw;
                    if side == 0 {
                        low[axis] + edge
                    } else {
                        high[axis] - edge
                    }
                };
                let mut center = [0.0; 3];
                center[u] = inset(corner & 1, u);
                center[v] = inset(corner >> 1, v);
                let ends = [face.min(face + 2.0 * out), face.max(face + 2.0 * out)];
                facets.extend(cylinder(center, normal, ends, screw, METAL));
                // The slot of the screw.
                let mut a = center;
                let mut b = center;
                let turned = if rng.random_bool(0.5) { (u, v) } else { (v, u) };
                a[turned.0] -= screw * 0.8;
                b[turned.0] += screw * 0.8;
                a[turned.1] -= screw * 0.2;
                b[turned.1] += screw * 0.2;
                a[normal] = face.min(face + 2.5 * out);
                b[normal] = face.max(face + 2.5 * out);
                facets.extend(block(a, b, DARK));
            }
        }
    }
    facets
}

/// Returns a darker shade of a color.
pub(crate) fn shaded(color: Color) -> Color {
    color.map(|channel| 0.55 * channel)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_round_bar_has_its_size() {
        let facets = cylinder([0.0, 0.01, 0.0], 0, [-0.02, 0.02], 0.005, METAL);
        for corner in facets.iter().flat_map(|facet| facet.corners) {
            assert!(corner.x.abs() <= 0.02 + 1e-6);
            assert!((corner.y - 0.01).hypot(corner.z) <= 0.005 + 1e-6);
        }
    }
}
