//! The result: what the readings tell about the weight, with its uncertainty.

use crate::{Error, Gravity, Up};
use mechanism::{LinkId, Mechanism};
use nalgebra::{DMatrix, DVector};

/// A value and its standard deviation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Estimate {
    pub value: f64,
    pub deviation: f64,
}

/// Whether masses are in kilograms or only in proportion to each other.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Scale {
    Kilograms,
    Proportions,
}

/// One of the four unknowns of a part.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Term {
    Mass,
    /// Mass times the place of the center along x of the part (kilograms times meters).
    MomentX,
    MomentY,
    MomentZ,
}

impl Term {
    pub const ALL: [Term; 4] = [Term::Mass, Term::MomentX, Term::MomentY, Term::MomentZ];
}

/// A weighted sum of unknowns that the readings can tell.
#[derive(Clone, Debug, PartialEq)]
pub struct Combination {
    pub terms: Vec<(LinkId, Term, f64)>,
    pub value: Estimate,
}

/// The solution of one set of readings.
#[derive(Clone, Debug)]
pub struct Weights {
    pub(crate) mechanism: Mechanism,
    pub(crate) links: Vec<LinkId>,
    /// The four unknowns of each link of `links`.
    pub(crate) theta: DVector<f64>,
    /// Covariance of the unknowns, the motor units and the two tilts of up, in this order.
    pub(crate) covariance: DMatrix<f64>,
    /// Size of each unknown that was expected before the readings.
    pub(crate) prior: DVector<f64>,
    /// Directions, in unknowns divided by `prior`, that the readings do not tell.
    pub(crate) untold: DMatrix<f64>,
    pub scale: Scale,
    /// The direction against gravity, as given or as the readings show it.
    pub up: Up,
    /// Whether the readings told the direction against gravity better than it was given.
    pub up_from_readings: bool,
    /// Newton meters for a load of 1, for each motor that has load readings and a unit.
    pub units: Vec<Option<Estimate>>,
    /// Root of the mean square of the errors of the fit, over their expected size. Near 1
    /// when the model fits the readings.
    pub misfit: f64,
}

impl Weights {
    /// The value of a weighted sum of unknowns, or `None` when the readings cannot tell it.
    pub fn combination(&self, terms: &[(LinkId, Term, f64)]) -> Option<Estimate> {
        let mut w = DVector::zeros(self.theta.len());
        for &(link, term, factor) in terms {
            let column = self.links.iter().position(|l| *l == link)?;
            w[4 * column + term as usize] += factor;
        }
        let scaled = w.component_mul(&self.prior.rows(0, w.len()));
        let lost = (self.untold.rows(0, w.len()).transpose() * &scaled).norm();
        (scaled.norm() > 0.0 && lost < 0.02 * scaled.norm()).then(|| self.estimate(&w))
    }

    fn estimate(&self, w: &DVector<f64>) -> Estimate {
        let n = w.len();
        let variance = (w.transpose() * self.covariance.view((0, 0), (n, n)) * w)[0];
        Estimate {
            value: w.dot(&self.theta),
            deviation: variance.max(0.0).sqrt(),
        }
    }

    /// The simplest sums of unknowns that the readings can tell. Every sum that they can tell
    /// is a mix of these.
    pub fn combinations(&self) -> Vec<Combination> {
        let n = self.theta.len();
        // Told sums of the unknowns alone: those square to every untold direction.
        let lost = self.untold.rows(0, n).transpose();
        let told = null_space(&lost, 1e-6);
        let mut rows = told.transpose();
        for column in 0..n {
            rows.column_mut(column).scale_mut(1.0 / self.prior[column]);
        }
        reduce(&mut rows);
        let sum = |row: usize| {
            let w: DVector<f64> = rows.row(row).transpose();
            let most = w.amax();
            (most > 0.0).then(|| Combination {
                terms: (0..n)
                    .filter(|&i| w[i].abs() > 1e-6 * most)
                    .map(|i| (self.links[i / 4], Term::ALL[i % 4], w[i]))
                    .collect(),
                value: self.estimate(&w),
            })
        };
        (0..rows.nrows()).filter_map(sum).collect()
    }

    /// The torque that gravity asks of each motor at these joint positions, in newton meters.
    pub fn torques(&self, joints: &[f64]) -> Result<Vec<Estimate>, Error> {
        let gravity = Gravity::new(&self.mechanism)?;
        let rows = gravity.regressor(joints, self.up.direction)?;
        Ok((0..rows.nrows())
            .map(|motor| self.estimate(&rows.row(motor).transpose()))
            .collect())
    }
}

/// An orthonormal base of the vectors that `matrix` sends to nothing: the right singular
/// vectors whose singular values are at most `least`.
pub(crate) fn null_space(matrix: &DMatrix<f64>, least: f64) -> DMatrix<f64> {
    let n = matrix.ncols();
    // Rows of zeros make the decomposition give all n right vectors.
    let mut square = DMatrix::zeros(matrix.nrows().max(n), n);
    square.view_mut((0, 0), matrix.shape()).copy_from(matrix);
    let svd = square.svd(false, true);
    let right = svd.v_t.expect("asked for");
    let kept: Vec<_> = (0..n)
        .filter(|&i| svd.singular_values[i] <= least)
        .map(|i| right.row(i).transpose())
        .collect();
    if kept.is_empty() {
        DMatrix::zeros(n, 0)
    } else {
        DMatrix::from_columns(&kept)
    }
}

/// Brings the rows to reduced row echelon form, which has the fewest terms in each row.
fn reduce(rows: &mut DMatrix<f64>) {
    let mut done = 0;
    for column in 0..rows.ncols() {
        if done == rows.nrows() {
            break;
        }
        let (mut best, mut size) = (done, 0.0);
        for row in done..rows.nrows() {
            if rows[(row, column)].abs() > size {
                (best, size) = (row, rows[(row, column)].abs());
            }
        }
        if size < 1e-6 {
            continue;
        }
        rows.swap_rows(done, best);
        let lead = rows[(done, column)];
        rows.row_mut(done).scale_mut(1.0 / lead);
        for row in 0..rows.nrows() {
            let factor = rows[(row, column)];
            if row != done && factor != 0.0 {
                let pivot = rows.row(done).clone_owned();
                let mut target = rows.row_mut(row);
                target -= pivot * factor;
            }
        }
        done += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_the_null_space_and_the_simplest_rows() {
        let matrix = DMatrix::from_row_slice(1, 3, &[1.0, 1.0, 0.0]);
        let lost = null_space(&matrix, 1e-9);
        assert_eq!(lost.ncols(), 2);
        assert!((&matrix * &lost).norm() < 1e-9);
        let mut rows = DMatrix::from_row_slice(2, 3, &[1.0, 1.0, 1.0, 1.0, 1.0, 0.0]);
        reduce(&mut rows);
        assert_eq!(
            rows,
            DMatrix::from_row_slice(2, 3, &[1.0, 1.0, 0.0, 0.0, 0.0, 1.0])
        );
    }
}
