//! The cubes of a part, and which of its sides a camera saw.

use crate::grid::Grid;

/// What happened to a cube.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Cube {
    /// Part of the solid.
    Kept,
    /// A camera saw through it.
    Carved,
    /// Never a candidate, because it is too far from the points.
    Outside,
}

/// The solid of one part.
pub(crate) struct Solid {
    pub grid: Grid,
    pub cubes: Vec<Cube>,
}

/// A separate piece smaller than this share of the largest one is an error of the pictures.
const CRUMB: f64 = 0.02;

impl Solid {
    /// Removes crumbs and fills holes that no way from outside reaches.
    pub fn cleaned(mut self) -> Self {
        let pieces = self.pieces(|cube| cube == Cube::Kept);
        let largest = pieces.iter().map(Vec::len).max().unwrap_or(0);
        for piece in pieces {
            if (piece.len() as f64) < CRUMB * largest as f64 {
                piece
                    .into_iter()
                    .for_each(|at| self.cubes[at] = Cube::Carved);
            }
        }
        for hole in self.pieces(|cube| cube != Cube::Kept) {
            let open = |&at: &usize| self.grid.sides(at).contains(&None);
            if !hole.iter().any(open) {
                hole.into_iter().for_each(|at| self.cubes[at] = Cube::Kept);
            }
        }
        self
    }

    /// Groups of connected cubes for which `belongs` is true.
    fn pieces(&self, belongs: impl Fn(Cube) -> bool) -> Vec<Vec<usize>> {
        let mut open: Vec<bool> = self.cubes.iter().map(|&cube| belongs(cube)).collect();
        let mut pieces = vec![];
        for start in 0..open.len() {
            if !std::mem::take(&mut open[start]) {
                continue;
            }
            let mut piece = vec![start];
            let mut next = 0;
            while let Some(&at) = piece.get(next) {
                next += 1;
                for side in self.grid.sides(at).into_iter().flatten() {
                    if std::mem::take(&mut open[side]) {
                        piece.push(side);
                    }
                }
            }
            pieces.push(piece);
        }
        pieces
    }

    /// The indices of the kept cubes.
    pub fn kept(&self) -> impl Iterator<Item = usize> {
        (0..self.cubes.len()).filter(|&at| self.cubes[at] == Cube::Kept)
    }

    /// The kept cubes at the surface. Each has the number of its open sides that a camera saw
    /// through, and the number of all its open sides.
    pub fn skin(&self) -> Vec<(usize, [usize; 2])> {
        let sides = |at: usize| {
            let around = self
                .grid
                .sides(at)
                .map(|side| side.map(|side| self.cubes[side]));
            let open = around
                .iter()
                .filter(|side| **side != Some(Cube::Kept))
                .count();
            let seen = around
                .iter()
                .filter(|side| **side == Some(Cube::Carved))
                .count();
            (at, [seen, open])
        };
        self.kept()
            .map(sides)
            .filter(|(_, [_, open])| *open > 0)
            .collect()
    }

    /// The share of the surface that a camera saw through from outside. The rest ends where
    /// the search ended, so the part can be smaller there.
    pub fn seen_share(&self) -> f64 {
        let skin = self.skin();
        let [seen, open] = [0, 1].map(|which| skin.iter().map(|(_, s)| s[which]).sum::<usize>());
        seen as f64 / open.max(1) as f64
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use nalgebra::Point3;

    /// A solid of `size` cubes for each axis, where `kept` decides about each cube.
    pub(crate) fn solid(size: usize, kept: impl Fn([usize; 3]) -> bool) -> Solid {
        let far = size as f64 - 1.0;
        let grid = Grid::around(Point3::origin(), Point3::new(far, far, far), 1.0);
        let cube = |at: usize| {
            if kept(grid.cell(at)) {
                Cube::Kept
            } else {
                Cube::Carved
            }
        };
        Solid {
            cubes: (0..grid.len()).map(cube).collect(),
            grid,
        }
    }

    #[test]
    fn crumbs_go_and_closed_holes_are_filled() {
        let crumb = [0, 0, 0];
        let hole = [5, 5, 5];
        let block = |cell: [usize; 3]| cell.iter().all(|at| (2..9).contains(at)) && cell != hole;
        let solid = solid(12, |cell| block(cell) || cell == crumb).cleaned();
        assert_eq!(solid.kept().count(), 7 * 7 * 7);
        assert_eq!(solid.seen_share(), 1.0);
    }

    #[test]
    fn a_side_at_the_end_of_the_search_is_not_seen() {
        let mut solid = solid(6, |cell| cell.iter().all(|at| (1..5).contains(at)));
        for at in 0..solid.cubes.len() {
            if solid.grid.cell(at)[0] == 0 {
                solid.cubes[at] = Cube::Outside;
            }
        }
        assert!((solid.seen_share() - 5.0 / 6.0).abs() < 1e-9);
    }
}
