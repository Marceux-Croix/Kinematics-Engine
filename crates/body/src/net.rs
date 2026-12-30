//! A closed net of triangles around the cubes of a solid.
//!
//! The method is that of surface nets (S. Gibson, 1998): each group of eight neighboring
//! middles that are not all inside or all outside gets one corner, and each pair of an inside
//! and an outside middle gets one square between four corners.

use crate::solid::Solid;
use nalgebra::{Point3, Vector3};
use std::collections::HashMap;

/// The smoothed value above which a place is inside.
const LEVEL: f64 = 0.5;
/// The middle of a kept cube gets at least the first value, and every other at most the
/// second. So smoothing never moves the surface past the middle of a kept cube.
const KEPT: f64 = 0.62;
const EMPTY: f64 = 0.45;

/// Returns the corners and triangles of the net. The triangles turn counterclockwise when seen
/// from outside.
pub(crate) fn net(solid: &Solid) -> (Vec<Point3<f64>>, Vec<[usize; 3]>) {
    let field = Field::new(solid);
    let mut corners = vec![];
    let mut numbers: HashMap<[usize; 3], usize> = HashMap::new();
    let mut triangles = vec![];
    let [x, y, z] = field.size;
    let cells = || {
        let rows = (0..z - 1).flat_map(move |c| (0..y - 1).map(move |b| [b, c]));
        rows.flat_map(move |[b, c]| (0..x - 1).map(move |a| [a, b, c]))
    };
    for cell in cells() {
        if let Some(place) = field.corner(cell) {
            numbers.insert(cell, corners.len());
            corners.push(solid.grid.first + place * solid.grid.step);
        }
    }
    for (from, axis) in cells().flat_map(|cell| (0..3).map(move |axis| (cell, axis))) {
        let mut to = from;
        to[axis] += 1;
        let [starts_inside, ends_inside] = [from, to].map(|at| field.at(at) > LEVEL);
        if starts_inside == ends_inside {
            continue;
        }
        let [u, v] = [(axis + 1) % 3, (axis + 2) % 3];
        let mut around = [[1, 1], [0, 1], [0, 0], [1, 0]].map(|[back_u, back_v]| {
            let mut cell = from;
            cell[u] -= back_u;
            cell[v] -= back_v;
            numbers[&cell]
        });
        if ends_inside {
            around.reverse();
        }
        let [a, b, c, d] = around;
        triangles.push([a, b, c]);
        triangles.push([a, c, d]);
    }
    (corners, triangles)
}

/// Smoothed values at the middles of the cubes, with one empty layer around.
struct Field {
    size: [usize; 3],
    values: Vec<f64>,
}

impl Field {
    fn new(solid: &Solid) -> Self {
        let inner = solid.grid.size;
        // Two layers, so that no pair of middles starts outside the field.
        let size = inner.map(|side| side + 4);
        let mut field = Self {
            size,
            values: vec![0.0; size.iter().product()],
        };
        let mut kept = vec![];
        for at in solid.kept() {
            let index = field.index(solid.grid.cell(at).map(|side| side + 2));
            field.values[index] = 1.0;
            kept.push(index);
        }
        for step in [1, size[0], size[0] * size[1]] {
            let old = field.values.clone();
            for index in step..old.len() - step {
                field.values[index] =
                    0.25 * (old[index - step] + old[index + step]) + 0.5 * old[index];
            }
        }
        let mut is_kept = vec![false; field.values.len()];
        kept.into_iter().for_each(|index| is_kept[index] = true);
        for (value, kept) in field.values.iter_mut().zip(is_kept) {
            *value = if kept {
                value.max(KEPT)
            } else {
                value.min(EMPTY)
            };
        }
        field
    }

    fn index(&self, [x, y, z]: [usize; 3]) -> usize {
        (z * self.size[1] + y) * self.size[0] + x
    }

    fn at(&self, cell: [usize; 3]) -> f64 {
        self.values[self.index(cell)]
    }

    /// The mean place where the surface crosses the edges between eight middles, in cubes from
    /// the first cube of the solid. `None` when it crosses none.
    fn corner(&self, cell: [usize; 3]) -> Option<Vector3<f64>> {
        let mut sum = Vector3::zeros();
        let mut count = 0.0;
        for start in 0..8_usize {
            for axis in (0..3).filter(|axis| start >> axis & 1 == 0) {
                let ends = [start, start | 1 << axis]
                    .map(|corner| [0, 1, 2].map(|axis| cell[axis] + (corner >> axis & 1)));
                let [from, to] = ends.map(|end| self.at(end));
                if (from > LEVEL) != (to > LEVEL) {
                    let mut place = Vector3::from(ends[0].map(|side| side as f64 - 2.0));
                    place[axis] += (LEVEL - from) / (to - from);
                    sum += place;
                    count += 1.0;
                }
            }
        }
        (count > 0.0).then(|| sum / count)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        solid::tests::solid,
        surface::{is_inside, tests::is_closed},
    };

    #[test]
    fn a_single_cube_gets_a_closed_net_around_its_middle() {
        let (corners, triangles) = net(&solid(3, |cell| cell == [0, 1, 2]));
        assert_eq!((corners.len(), triangles.len()), (8, 12));
        assert!(is_closed(&triangles));
        assert!(is_inside(&corners, &triangles, &Point3::new(0.0, 1.0, 2.0)));
        assert!(!is_inside(
            &corners,
            &triangles,
            &Point3::new(1.0, 1.0, 2.0)
        ));
    }
}
