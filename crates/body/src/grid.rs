//! A block of small cubes (voxels) in the frame of a part.

use nalgebra::{Point3, Vector3};

/// Where the cubes are. Cube `[x, y, z]` has the index `(z * size[1] + y) * size[0] + x`.
#[derive(Clone, Debug)]
pub(crate) struct Grid {
    /// Middle of the first cube.
    pub first: Point3<f64>,
    /// Length of the side of a cube.
    pub step: f64,
    /// Number of cubes along each axis.
    pub size: [usize; 3],
}

impl Grid {
    /// A grid that covers the box between two corners.
    pub fn around(low: Point3<f64>, high: Point3<f64>, step: f64) -> Self {
        let size = [0, 1, 2].map(|axis| ((high[axis] - low[axis]) / step).ceil() as usize + 1);
        Self {
            first: low,
            step,
            size,
        }
    }

    /// The number of cubes.
    pub fn len(&self) -> usize {
        self.size.iter().product()
    }

    /// The place of a cube along each axis.
    pub fn cell(&self, index: usize) -> [usize; 3] {
        let [x, y, _] = self.size;
        [index % x, index / x % y, index / x / y]
    }

    /// The middle of a cube.
    pub fn middle(&self, index: usize) -> Point3<f64> {
        let steps = self.cell(index).map(|at| at as f64 * self.step);
        self.first + Vector3::from(steps)
    }

    /// The cubes that share a side with this one. `None` past the end of the grid.
    pub fn sides(&self, index: usize) -> [Option<usize>; 6] {
        let cell = self.cell(index);
        let steps = [1, self.size[0], self.size[0] * self.size[1]];
        let side = |axis: usize, up: bool| match up {
            true => (cell[axis] + 1 < self.size[axis]).then(|| index + steps[axis]),
            false => (cell[axis] > 0).then(|| index - steps[axis]),
        };
        [
            side(0, false),
            side(0, true),
            side(1, false),
            side(1, true),
            side(2, false),
            side(2, true),
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cubes_have_places_and_neighbors() {
        let grid = Grid::around(Point3::origin(), Point3::new(1.0, 2.0, 3.0), 1.0);
        assert_eq!((grid.size, grid.len()), ([2, 3, 4], 24));
        let index = 2 * 6 + 2 + 1;
        assert_eq!(grid.cell(index), [1, 1, 2]);
        assert_eq!(grid.middle(index), Point3::new(1.0, 1.0, 2.0));
        let sides = grid.sides(index);
        assert_eq!(sides[1], None);
        assert_eq!(sides[4], Some(index - 6));
        assert_eq!(sides[5], Some(index + 6));
    }
}
