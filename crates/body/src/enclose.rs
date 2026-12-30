//! Moves the corners of a net outward until it holds all places that belong inside.

use crate::surface::is_inside;
use nalgebra::{Point3, Vector3};

/// Most rounds. One or two are usual.
const ROUNDS: usize = 12;
/// Extra way in each round, as a share of the missing distance. It grows from round to round.
const EXTRA: f64 = 0.1;

/// Moves corners until every place in `places` is inside the net. `step` is a small length,
/// the side of a cube.
pub(crate) fn enclose(
    corners: &mut [Point3<f64>],
    triangles: &[[usize; 3]],
    places: &[Point3<f64>],
    step: f64,
) {
    for round in 1..=ROUNDS {
        let mut moves = vec![Vector3::zeros(); corners.len()];
        let mut done = true;
        for place in places {
            if is_inside(corners, triangles, place) {
                continue;
            }
            done = false;
            let (triangle, near) = nearest(corners, triangles, place);
            let missing = place - near;
            let along = missing.try_normalize(1e-12).unwrap_or_else(Vector3::zeros);
            let way = missing * (1.0 + EXTRA * round as f64) + along * 0.02 * step;
            for corner in triangles[triangle] {
                if way.norm() > moves[corner].norm() {
                    moves[corner] = way;
                }
            }
        }
        if done {
            return;
        }
        corners
            .iter_mut()
            .zip(moves)
            .for_each(|(corner, way)| *corner += way);
    }
}

/// The triangle nearest to a place, and the nearest point on it.
pub(crate) fn nearest(
    corners: &[Point3<f64>],
    triangles: &[[usize; 3]],
    place: &Point3<f64>,
) -> (usize, Point3<f64>) {
    let mut best = (f64::INFINITY, 0, *place);
    for (index, triangle) in triangles.iter().enumerate() {
        let near = on_triangle(place, triangle.map(|corner| corners[corner]));
        let far = (near - place).norm_squared();
        if far < best.0 {
            best = (far, index, near);
        }
    }
    (best.1, best.2)
}

/// The point of a triangle nearest to a place (C. Ericson, "Real-Time Collision Detection",
/// 2005, chapter 5.1.5).
fn on_triangle(place: &Point3<f64>, [a, b, c]: [Point3<f64>; 3]) -> Point3<f64> {
    let (ab, ac) = (b - a, c - a);
    let [d1, d2] = [ab, ac].map(|side| side.dot(&(place - a)));
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let [d3, d4] = [ab, ac].map(|side| side.dot(&(place - b)));
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return a + ab * (d1 / (d1 - d3).max(1e-300));
    }
    let [d5, d6] = [ab, ac].map(|side| side.dot(&(place - c)));
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return a + ac * (d2 / (d2 - d6).max(1e-300));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && d4 >= d3 && d5 >= d6 {
        return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)).max(1e-300));
    }
    let all = (va + vb + vc).max(1e-300);
    a + ab * (vb / all) + ac * (vc / all)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{net::net, solid::tests::solid};

    #[test]
    fn a_net_grows_around_a_place_outside() {
        let (mut corners, triangles) =
            net(&solid(7, |cell| cell.iter().all(|at| (2..5).contains(at))));
        let places = [Point3::new(5.5, 3.0, 3.0), Point3::new(3.0, 3.0, 3.0)];
        assert!(!is_inside(&corners, &triangles, &places[0]));
        enclose(&mut corners, &triangles, &places, 1.0);
        assert!(
            places
                .iter()
                .all(|place| is_inside(&corners, &triangles, place))
        );
    }

    #[test]
    fn the_nearest_point_can_be_on_a_side_a_corner_or_an_edge() {
        let triangle = [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 2.0, 0.0]].map(Point3::from);
        for (place, near) in [
            ([0.5, 0.5, 3.0], [0.5, 0.5, 0.0]),
            ([-1.0, -1.0, 1.0], [0.0, 0.0, 0.0]),
            ([1.0, -5.0, 0.0], [1.0, 0.0, 0.0]),
            ([2.0, 2.0, 0.0], [1.0, 1.0, 0.0]),
        ] {
            let got = on_triangle(&place.into(), triangle);
            assert!((got - Point3::from(near)).norm() < 1e-9, "{place:?} {got}");
        }
    }
}
