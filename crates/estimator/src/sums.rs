//! Adds up the derivatives of all pixels of one point for the solver.
//!
//! The solver needs the sum, over all seen pixels, of the products of the derivatives. All
//! pictures of one point depend on the same few unknowns. So the products are first summed in a
//! small dense block and go into the large matrix once for each point. This is the innermost
//! loop of the solver, where most of its time goes.

use crate::residuals::Row;
use nalgebra::{DMatrix, DVector, Matrix3, Vector2, Vector3};

/// The sums for one point, over pixels that depend on the same shared unknowns.
pub(crate) struct Sums {
    /// The indices of the shared unknowns.
    columns: Vec<usize>,
    /// Products of the effects of two unknowns, row by row. Only entries on the diagonal and to
    /// the right of it are filled, because the block is symmetric.
    products: Vec<f64>,
    /// Product of the effect of each unknown with the error.
    pull: Vec<f64>,
    /// Products of the effect of each unknown with the three effects of the place of the point.
    coupling: Vec<Vector3<f64>>,
    /// Products of the effects of the place of the point with each other.
    square: Matrix3<f64>,
    /// Products of the effects of the place of the point with the error.
    gradient: Vector3<f64>,
}

/// The part of the linear system that belongs to the place of one point.
#[derive(Clone)]
pub(crate) struct PointBlock {
    /// Products of the three effects of the place with each other.
    pub square: Matrix3<f64>,
    /// Products of these effects with the error.
    pub gradient: Vector3<f64>,
    /// Index of each shared unknown, with its products with the three effects of the place.
    pub coupling: Vec<(usize, Vector3<f64>)>,
}

impl PointBlock {
    /// Returns a block without any pixel.
    pub fn empty() -> Self {
        Self {
            square: Matrix3::zeros(),
            gradient: Vector3::zeros(),
            coupling: vec![],
        }
    }
}

impl Sums {
    /// Returns whether a row has the same unknowns, in the same order, as these sums.
    pub fn fits(&self, row: &Row) -> bool {
        let own = row.shared.iter().map(|(column, _)| column);
        self.columns.iter().eq(own)
    }

    /// Returns empty sums for the unknowns of a row. The row itself is not added.
    pub fn for_row(row: &Row) -> Self {
        let count = row.shared.len();
        Self {
            columns: row.shared.iter().map(|(column, _)| *column).collect(),
            products: vec![0.0; count * count],
            pull: vec![0.0; count],
            coupling: vec![Vector3::zeros(); count],
            square: Matrix3::zeros(),
            gradient: Vector3::zeros(),
        }
    }

    /// Adds one seen pixel. `weight` says how much it counts. The row must have the unknowns of
    /// these sums.
    pub fn add(&mut self, row: &Row, weight: f64) {
        let count = row.shared.len();
        self.square += row.point.transpose() * row.point * weight;
        self.gradient += row.point.transpose() * row.error * weight;
        for (index, (_, effect)) in row.shared.iter().enumerate() {
            let heavy: Vector2<f64> = effect * weight;
            self.pull[index] += heavy.dot(&row.error);
            self.coupling[index] += row.point.tr_mul(&heavy);
            let line = &mut self.products[index * count + index..(index + 1) * count];
            for (sum, (_, other)) in line.iter_mut().zip(&row.shared[index..]) {
                *sum += heavy.x * other.x + heavy.y * other.y;
            }
        }
    }

    /// Adds the sums to the large matrix and gradient of the shared unknowns, and to the block
    /// of the point.
    pub fn spread(
        &self,
        shared: &mut DMatrix<f64>,
        gradient: &mut DVector<f64>,
        point: &mut PointBlock,
    ) {
        let count = self.columns.len();
        point.square += self.square;
        point.gradient += self.gradient;
        for (index, &a) in self.columns.iter().enumerate() {
            gradient[a] += self.pull[index];
            let pull = self.coupling[index];
            match point.coupling.iter_mut().find(|(column, _)| *column == a) {
                Some((_, total)) => *total += pull,
                None => point.coupling.push((a, pull)),
            }
            shared[(a, a)] += self.products[index * count + index];
            for later in index + 1..count {
                let (b, product) = (self.columns[later], self.products[index * count + later]);
                shared[(a, b)] += product;
                shared[(b, a)] += product;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::Matrix2x3;

    fn row(seed: f64) -> Row {
        let wave = |n: f64| (3.0 * seed + 1.7 * n).sin();
        Row {
            error: Vector2::new(wave(0.0), wave(1.0)),
            shared: [4, 1, 6]
                .map(|column| {
                    let n = column as f64;
                    (column, Vector2::new(wave(n), wave(n + 0.5)))
                })
                .to_vec(),
            point: Matrix2x3::from_fn(|r, c| wave((3 * r + c) as f64 + 10.0)),
        }
    }

    #[test]
    fn the_sums_are_those_of_the_whole_matrices() {
        let (mut shared, mut gradient) = (DMatrix::zeros(8, 8), DVector::zeros(8));
        let mut point = PointBlock::empty();
        let mut sums = Sums::for_row(&row(0.0));
        let (mut whole, mut pull) = (DMatrix::zeros(8, 8), DVector::zeros(8));
        let mut coupling = DMatrix::zeros(8, 3);
        for step in 0..5 {
            let (row, weight) = (row(step as f64), 0.5 + step as f64);
            assert!(sums.fits(&row));
            sums.add(&row, weight);
            let mut effects = DMatrix::zeros(2, 8);
            for (column, effect) in &row.shared {
                effects.set_column(*column, effect);
            }
            whole += effects.transpose() * &effects * weight;
            pull += effects.transpose() * row.error * weight;
            coupling += effects.transpose() * row.point * weight;
        }
        sums.spread(&mut shared, &mut gradient, &mut point);
        assert!((shared - whole).norm() < 1e-9 && (gradient - pull).norm() < 1e-9);
        assert_eq!(point.coupling.len(), 3);
        for (column, sum) in &point.coupling {
            assert!((coupling.row(*column).transpose() - sum).norm() < 1e-9);
        }
    }
}
