//! The surface of a part as a closed net of triangles.

use crate::{enclose::enclose, net::net, simplify::simplify, solid::Solid};
use nalgebra::Point3;

/// Most triangles for one part.
const MOST_TRIANGLES: usize = 2000;

/// A closed surface in the frame of a part.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Surface {
    pub corners: Vec<Point3<f64>>,
    /// Three corner numbers each, counterclockwise when seen from outside.
    pub triangles: Vec<[usize; 3]>,
    /// For each triangle, whether a camera saw past the part there. Elsewhere the surface only
    /// marks the end of the search, and the real part can be smaller.
    pub seen: Vec<bool>,
}

impl Surface {
    /// Makes the surface of a solid. The middle of every kept cube is inside.
    pub(crate) fn around(solid: &Solid) -> Self {
        let (corners, triangles) = net(solid);
        let (mut corners, triangles) = simplify(corners, triangles, MOST_TRIANGLES);
        let skin: Vec<(Point3<f64>, bool)> = solid
            .skin()
            .into_iter()
            .map(|(at, [seen, open])| (solid.grid.middle(at), 2 * seen >= open))
            .collect();
        let places: Vec<Point3<f64>> = skin.iter().map(|(place, _)| *place).collect();
        enclose(&mut corners, &triangles, &places, solid.grid.step);
        let is_seen = |triangle: &[usize; 3]| {
            let sum = triangle.iter().map(|&corner| corners[corner].coords);
            let middle = Point3::from(sum.sum::<nalgebra::Vector3<f64>>() / 3.0);
            let far = |place: &Point3<f64>| (place - middle).norm_squared();
            let near = skin.iter().min_by(|a, b| far(&a.0).total_cmp(&far(&b.0)));
            near.is_some_and(|(_, seen)| *seen)
        };
        Self {
            seen: triangles.iter().map(is_seen).collect(),
            corners,
            triangles,
        }
    }

    /// Whether a place is inside the surface.
    pub fn contains(&self, place: &Point3<f64>) -> bool {
        is_inside(&self.corners, &self.triangles, place)
    }
}

/// Whether a closed net winds around a place. It adds the solid angles of all triangles, by
/// the formula of A. van Oosterom and J. Strackee, 1983. This also works where triangles cut
/// each other.
pub(crate) fn is_inside(
    corners: &[Point3<f64>],
    triangles: &[[usize; 3]],
    place: &Point3<f64>,
) -> bool {
    let angle = |triangle: &[usize; 3]| {
        let [a, b, c] = triangle.map(|corner| corners[corner] - place);
        let [la, lb, lc] = [a, b, c].map(|side| side.norm());
        let below = la * lb * lc + a.dot(&b) * lc + b.dot(&c) * la + c.dot(&a) * lb;
        2.0 * a.dot(&b.cross(&c)).atan2(below)
    };
    triangles.iter().map(angle).sum::<f64>() > 2.0 * std::f64::consts::PI
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::solid::tests::solid;
    use std::collections::HashMap;

    /// Whether each edge is used as often in one direction as in the other.
    pub(crate) fn is_closed(triangles: &[[usize; 3]]) -> bool {
        let mut edges: HashMap<[usize; 2], i32> = HashMap::new();
        for [a, b, c] in triangles {
            for [from, to] in [[a, b], [b, c], [c, a]] {
                let up = from < to;
                let edge = if up { [*from, *to] } else { [*to, *from] };
                *edges.entry(edge).or_default() += if up { 1 } else { -1 };
            }
        }
        edges.values().all(|&uses| uses == 0)
    }

    #[test]
    fn the_surface_is_closed_small_and_holds_every_cube() {
        // A plate with an arm of one cube, a hollow and a step.
        let kept = |[x, y, z]: [usize; 3]| {
            let plate = (3..45).contains(&x) && (3..45).contains(&y) && (3..12).contains(&z);
            let hollow = (10..20).contains(&x) && (10..20).contains(&y) && z > 7;
            let arm = x == 25 && y == 25 && (12..30).contains(&z);
            plate && !hollow || arm
        };
        let solid = solid(48, kept);
        let surface = Surface::around(&solid);
        assert!(surface.triangles.len() <= MOST_TRIANGLES);
        assert!(is_closed(&surface.triangles));
        for at in solid.kept() {
            assert!(surface.contains(&solid.grid.middle(at)));
        }
        assert!(surface.seen.iter().all(|&seen| seen));
        assert!(!surface.contains(&Point3::new(15.0, 15.0, 10.0)));
        assert!(!surface.contains(&Point3::new(25.0, 28.0, 20.0)));
    }
}
