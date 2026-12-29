//! Adds up the effects of the unknowns on the pixels of one point.
//!
//! All pictures of a point depend on the same few unknowns. So the products are summed in a
//! small dense block, and go into the large matrix once for each point. This is the inner
//! loop of the solver.

use crate::residuals::Row;
use nalgebra::{DMatrix, DVector, Matrix3, Vector2, Vector3};

pub(crate) struct Sums {
    columns: Vec<usize>,
    /// Products of the effects of two unknowns, row by row. Only the second unknown at or
    /// after the first is filled.
    products: Vec<f64>,
    pull: Vec<f64>,
    coupling: Vec<Vector3<f64>>,
    square: Matrix3<f64>,
    gradient: Vector3<f64>,
}

/// What the point itself keeps.
#[derive(Clone)]
pub(crate) struct PointBlock {
    pub square: Matrix3<f64>,
    pub gradient: Vector3<f64>,
    /// Shared column with its coupling to the point.
    pub coupling: Vec<(usize, Vector3<f64>)>,
}

impl PointBlock {
    pub fn empty() -> Self {
        Self {
            square: Matrix3::zeros(),
            gradient: Vector3::zeros(),
            coupling: vec![],
        }
    }
}

impl Sums {
    pub fn new() -> Self {
        Self {
            columns: vec![],
            products: vec![],
            pull: vec![],
            coupling: vec![],
            square: Matrix3::zeros(),
            gradient: Vector3::zeros(),
        }
    }

    /// Whether a row has the same unknowns as those before it.
    pub fn fits(&self, row: &Row) -> bool {
        let own = row.shared.iter().map(|(column, _)| column);
        self.columns.iter().eq(own)
    }

    /// Begins with the unknowns of a row.
    pub fn begin(&mut self, row: &Row) {
        let count = row.shared.len();
        self.columns.clear();
        self.columns
            .extend(row.shared.iter().map(|(column, _)| *column));
        self.products.clear();
        self.products.resize(count * count, 0.0);
        self.pull.clear();
        self.pull.resize(count, 0.0);
        self.coupling.clear();
        self.coupling.resize(count, Vector3::zeros());
        self.square = Matrix3::zeros();
        self.gradient = Vector3::zeros();
    }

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

    /// Puts the sums where they belong.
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
        let mut sums = Sums::new();
        let (mut whole, mut pull) = (DMatrix::zeros(8, 8), DVector::zeros(8));
        let mut coupling = DMatrix::zeros(8, 3);
        for step in 0..5 {
            let (row, weight) = (row(step as f64), 0.5 + step as f64);
            if !sums.fits(&row) {
                sums.begin(&row);
            }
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
