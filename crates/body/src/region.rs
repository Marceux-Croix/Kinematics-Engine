//! The space in which a part can be, before any picture is used.
//!
//! The region is the smallest body with flat sides around the followed points and the joints
//! of the part, made wider on all sides. Points lie only on the sides that a camera saw, so
//! the part can reach past them.

use crate::grid::Grid;
use mechanism::Mechanism;
use nalgebra::{Point3, Vector3};

/// Number of flat sides.
const SIDES: usize = 128;
/// The region reaches this share of the machine's size past the points.
const PAST: f64 = 0.09;
/// Side of a cube as a share of the machine's size.
pub(crate) const STEP: f64 = 1.0 / 200.0;
/// Fewest points that say where a part is.
const FEWEST_POINTS: usize = 4;
/// A point this many times farther from the middle than the usual one is a tracking error.
const STRAY: f64 = 4.0;

/// The cubes in which the part `link` with these followed points can be, as a grid and a mark
/// for each cube. `None` for a part with too few points.
pub(crate) fn region(
    mechanism: &Mechanism,
    link: usize,
    points: &[Point3<f64>],
    size: f64,
) -> Option<(Grid, Vec<bool>)> {
    if points.len() < FEWEST_POINTS {
        return None;
    }
    let mut places = points.to_vec();
    places.push(Point3::origin());
    let next = mechanism
        .joints
        .iter()
        .filter(|joint| joint.parent.0 == link);
    places.extend(next.map(|joint| Point3::from(joint.origin.value.translation.vector)));
    let past = PAST * size;
    let walls: Vec<(Vector3<f64>, f64)> = directions()
        .map(|side| {
            let far = places.iter().map(|place| place.coords.dot(&side));
            (side, far.fold(f64::NEG_INFINITY, f64::max) + past)
        })
        .collect();
    let corner = |pick: fn(f64, f64) -> f64, past: f64| {
        let axis = |axis: usize| places.iter().map(|p| p[axis]).reduce(pick).unwrap_or(0.0) + past;
        Point3::new(axis(0), axis(1), axis(2))
    };
    let grid = Grid::around(corner(f64::min, -past), corner(f64::max, past), STEP * size);
    let inside = |index: usize| {
        let middle = grid.middle(index).coords;
        walls.iter().all(|(side, far)| middle.dot(side) <= *far)
    };
    let cubes = (0..grid.len()).map(inside).collect();
    Some((grid, cubes))
}

/// The followed points of a part without those far away from the others. Empty for a part with
/// too few points.
pub(crate) fn kept_points(mechanism: &Mechanism, link: usize) -> Vec<Point3<f64>> {
    let points: Vec<_> = mechanism.links[link]
        .points
        .iter()
        .map(|p| p.value)
        .collect();
    if points.len() < FEWEST_POINTS {
        return vec![];
    }
    let median = |mut values: Vec<f64>| {
        values.sort_by(f64::total_cmp);
        values[values.len() / 2]
    };
    let middle = [0, 1, 2].map(|axis| median(points.iter().map(|p| p[axis]).collect()));
    let away = |point: &Point3<f64>| (point - Point3::from(middle)).norm();
    let usual = median(points.iter().map(away).collect());
    points
        .into_iter()
        .filter(|p| away(p) <= STRAY * usual)
        .collect()
}

/// Directions spread evenly over a sphere, along a spiral.
fn directions() -> impl Iterator<Item = Vector3<f64>> {
    let turn = std::f64::consts::PI * (3.0 - 5.0_f64.sqrt());
    (0..SIDES).map(move |index| {
        let z = 1.0 - (2 * index + 1) as f64 / SIDES as f64;
        let (sin, cos) = (turn * index as f64).sin_cos();
        let wide = (1.0 - z * z).sqrt();
        Vector3::new(cos * wide, sin * wide, z)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use mechanism::{Learned, Link};

    fn machine(points: &[[f64; 3]]) -> Mechanism {
        let points = points.iter().map(|&p| Learned::estimated(p.into(), 0.0));
        Mechanism {
            links: vec![Link {
                name: "part".into(),
                points: points.collect(),
                shape: vec![],
                body: None,
                weight: None,
            }],
            ..Default::default()
        }
    }

    fn around(machine: &Mechanism, size: f64) -> Option<(Grid, Vec<bool>)> {
        region(machine, 0, &kept_points(machine, 0), size)
    }

    #[test]
    fn the_region_surrounds_the_points_and_ignores_a_stray_one() {
        let mut points = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 0.2, 0.0],
            [1.0, 0.2, 0.0],
        ];
        points.push([0.0, 9.0, 0.0]);
        let (grid, cubes) = around(&machine(&points), 1.0).unwrap();
        let has = |place: [f64; 3]| {
            let place = Point3::from(place);
            let half = grid.step * 0.87;
            (0..grid.len()).any(|at| cubes[at] && (grid.middle(at) - place).norm() < half)
        };
        assert!(points[..4].iter().all(|&point| has(point)));
        // It reaches far enough past them for a side that no camera saw.
        assert!(has([0.5, 0.1, 0.08]) && !has([0.5, 0.1, 0.13]));
        assert!(!has([0.0, 1.0, 0.0]));
    }

    #[test]
    fn a_part_without_points_has_no_region() {
        assert!(around(&machine(&[[0.0; 3]]), 1.0).is_none());
    }
}
