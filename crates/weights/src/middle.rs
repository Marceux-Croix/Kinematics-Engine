//! The middle of a solid shape and how far its material spreads.

use mechanism::Body;
use nalgebra::Vector3;

/// Where the center of the weight is, if the material is even.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Middle {
    /// In the frame of the part, in meters.
    pub place: Vector3<f64>,
    /// Root of the mean square distance of the material from the middle, in meters.
    pub spread: f64,
    /// In cubic meters.
    pub volume: f64,
}

impl Middle {
    /// Cuts the solid into one pyramid for each triangle, with the tip at a corner of the shape.
    /// `None` for a shape without volume.
    pub fn of(body: &Body, meters: f64) -> Option<Self> {
        let tip = body.corners.first()?.coords;
        let (mut volume, mut sum, mut squares) = (0.0, Vector3::zeros(), 0.0);
        for triangle in &body.triangles {
            let [a, b, c] = triangle.map(|corner| body.corners[corner].coords - tip);
            let part = a.dot(&b.cross(&c)) / 6.0;
            let all = a + b + c;
            volume += part;
            sum += part * all / 4.0;
            let own = a.norm_squared() + b.norm_squared() + c.norm_squared();
            squares += part * (own + all.norm_squared()) / 20.0;
        }
        if volume <= 0.0 {
            return None;
        }
        let place = sum / volume;
        let spread = (squares / volume - place.norm_squared()).max(0.0).sqrt();
        Some(Self {
            place: (place + tip) * meters,
            spread: spread * meters,
            volume: volume * meters.powi(3),
        })
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use nalgebra::Point3;

    /// A box from `low` with these sides.
    pub fn block(low: [f64; 3], sides: [f64; 3]) -> Body {
        let corners: Vec<_> = (0..8)
            .map(|n| {
                Point3::from(Vector3::from_fn(|k, _| {
                    low[k] + sides[k] * (n >> k & 1) as f64
                }))
            })
            .collect();
        let squares = [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ];
        let triangles: Vec<_> = squares
            .iter()
            .flat_map(|&[a, b, c, d]| [[a, b, c], [a, c, d]])
            .collect();
        Body {
            seen: vec![true; triangles.len()],
            corners,
            triangles,
            capsules: vec![],
        }
    }

    #[test]
    fn a_block_has_its_middle_and_its_spread() {
        let middle = Middle::of(&block([1.0, 2.0, 3.0], [2.0, 4.0, 6.0]), 0.5).unwrap();
        assert!((middle.place - Vector3::new(1.0, 2.0, 3.0)).norm() < 1e-9);
        // The mean square distance along a side of length s is s * s / 12.
        let spread = ((4.0 + 16.0 + 36.0) / 12.0_f64).sqrt();
        assert!((middle.spread - 0.5 * spread).abs() < 1e-9);
        assert!((middle.volume - 48.0 / 8.0).abs() < 1e-9);
    }

    #[test]
    fn a_flat_or_empty_shape_has_no_middle() {
        assert_eq!(Middle::of(&Body::default(), 1.0), None);
        assert_eq!(Middle::of(&block([0.0; 3], [1.0, 1.0, 0.0]), 1.0), None);
    }
}
