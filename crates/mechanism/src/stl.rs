//! Writes the surface of a solid shape as a binary STL file, a common mesh format. The file
//! holds a header of 80 bytes, the number of triangles, and 50 bytes for each triangle.

use crate::Body;
use nalgebra::{Point3, Vector3};

/// Must not begin with the word "solid", which marks the text form of the format.
const HEADER: &[u8] = b"learned part, lengths in meters";

/// The surface as the bytes of an STL file. `scale` is the meters in one length unit.
pub(crate) fn stl(body: &Body, scale: f64) -> Vec<u8> {
    let mut bytes = HEADER.to_vec();
    bytes.resize(80, b' ');
    bytes.extend((body.triangles.len() as u32).to_le_bytes());
    for triangle in &body.triangles {
        let corners: [Point3<f64>; 3] = triangle.map(|corner| body.corners[corner] * scale);
        let [a, b, c] = corners;
        let normal = (b - a).cross(&(c - a));
        let normal = normal.try_normalize(0.0).unwrap_or_else(Vector3::zeros);
        for direction in [normal, a.coords, b.coords, c.coords] {
            for value in direction.iter() {
                bytes.extend((*value as f32).to_le_bytes());
            }
        }
        // Two bytes that no common program uses.
        bytes.extend([0, 0]);
    }
    bytes
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_triangle_has_its_normal_and_its_corners_in_meters() {
        let corners = [[0.0; 3], [100.0, 0.0, 0.0], [0.0, 200.0, 50.0]];
        let body = Body {
            corners: corners.map(Point3::from).to_vec(),
            triangles: vec![[0, 1, 2]],
            seen: vec![true],
            capsules: vec![],
        };
        let bytes = stl(&body, 0.001);
        assert_eq!(bytes.len(), 134);
        assert!(!bytes.starts_with(b"solid"));
        assert_eq!(bytes[80..84], 1_u32.to_le_bytes());
        let (values, _) = bytes[84..132].as_chunks::<4>();
        let values: Vec<f32> = values.iter().map(|v| f32::from_le_bytes(*v)).collect();
        assert!(values[0] == 0.0 && values[1] < 0.0 && values[2] > 0.0);
        assert_eq!(values[3..], [0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.2, 0.05]);
    }
}
