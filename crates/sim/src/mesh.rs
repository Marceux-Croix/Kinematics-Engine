//! The outer shape of an arm as triangles, for pictures that look like a real arm.

use nalgebra::{Point3, Vector3};
use std::{collections::HashMap, sync::Arc};

/// A triangle in the frame of its link, with its color.
#[derive(Clone, Copy, Debug)]
pub struct Facet {
    pub corners: [Point3<f32>; 3],
    /// Direction of the smooth surface at each corner.
    pub normals: [Vector3<f32>; 3],
    pub color: [f32; 3],
}

/// The shape of each link, base first. Copies share the triangles.
#[derive(Clone, Debug)]
pub struct Mesh(pub Arc<Vec<Vec<Facet>>>);

const NUMBERS: usize = 9;
const BYTES: usize = 2 * NUMBERS + 1;
const STEP: f32 = 5e-5;

impl Mesh {
    /// Reads the format that `assets/make_links.py` writes. `colors` are listed
    /// by the color number in the file.
    pub(crate) fn read(mut bytes: &[u8], colors: &[[f32; 3]]) -> Self {
        let mut links = vec![];
        while let Some((count, rest)) = bytes.split_first_chunk::<4>() {
            let (facets, rest) = rest.split_at(u32::from_le_bytes(*count) as usize * BYTES);
            links.push(smooth(
                facets
                    .as_chunks::<BYTES>()
                    .0
                    .iter()
                    .map(|f| facet(f, colors))
                    .collect(),
            ));
            bytes = rest;
        }
        Self(Arc::new(links))
    }
}

impl Mesh {
    /// Shapes made in code, one list of triangles for each link, base first.
    pub(crate) fn new(links: Vec<Vec<Facet>>) -> Self {
        Self(Arc::new(links))
    }

    /// The most usual color of the arm, taken from the link after the base.
    pub(crate) fn color(&self) -> [f32; 3] {
        self.0[1][0].color
    }
}

/// Reads one triangle: 18 bytes of corner coordinates and one byte for the color.
fn facet(bytes: &[u8], colors: &[[f32; 3]]) -> Facet {
    let number = |index: usize| {
        let value = i16::from_le_bytes([bytes[2 * index], bytes[2 * index + 1]]);
        f32::from(value) * STEP
    };
    let corner = |index: usize| {
        let at = 3 * index;
        Point3::new(number(at), number(at + 1), number(at + 2))
    };
    let corners = [corner(0), corner(1), corner(2)];
    Facet {
        corners,
        normals: [flat_normal(&corners); 3],
        color: colors[usize::from(bytes[BYTES - 1])],
    }
}

/// Returns the direction that stands at a right angle on a flat triangle.
fn flat_normal([a, b, c]: &[Point3<f32>; 3]) -> Vector3<f32> {
    let normal = (b - a).cross(&(c - a));
    normal.try_normalize(1e-12).unwrap_or_else(Vector3::z)
}

/// Facets that meet at less than this angle (as a cosine) belong to one round surface.
const SAME_SURFACE: f32 = 0.82;

/// Rounds the look of the surface: each corner gets the average direction of the facets
/// around it, but not across an edge.
fn smooth(mut facets: Vec<Facet>) -> Vec<Facet> {
    let key =
        |corner: &Point3<f32>| [corner.x, corner.y, corner.z].map(|v| (v / STEP).round() as i32);
    let mut around: HashMap<[i32; 3], Vec<Vector3<f32>>> = HashMap::new();
    for facet in &facets {
        let [a, b, c] = &facet.corners;
        // Large facets count more.
        let weighted = facet.normals[0] * (b - a).cross(&(c - a)).norm();
        for corner in &facet.corners {
            around.entry(key(corner)).or_default().push(weighted);
        }
    }
    for facet in &mut facets {
        let own = facet.normals[0];
        for (normal, corner) in facet.normals.iter_mut().zip(&facet.corners) {
            let near = around[&key(corner)].iter();
            let same = near.filter(|other| other.dot(&own) > SAME_SURFACE * other.norm());
            *normal = same
                .sum::<Vector3<f32>>()
                .try_normalize(1e-12)
                .unwrap_or(own);
        }
    }
    facets
}
