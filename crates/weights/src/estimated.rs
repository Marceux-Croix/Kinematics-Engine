//! An estimate of the weight of each part alone, from what the motors tell and from the shape.
//!
//! The readings tell moments (weight times the place of the center) and sums over neighbors, but
//! mostly not the weight of one part. The middle of the solid shape is a guess of the center.
//! With it, a moment gives a weight. The guess assumes even material, so it enters as extra
//! evidence with a wide error, and the result is an estimate, not a measurement.

use crate::{Estimate, Weights, middle::Middle};
use mechanism::LinkId;
use nalgebra::{DMatrix, DVector, Vector3};

/// Usual distance between the center of the weight and the middle of the shape, along one
/// direction, as a share of the spread of the shape. From published data of two real arms.
const OFF: f64 = 0.35;
/// A weight is given only when its deviation is under this share of it.
const SURE: f64 = 0.5;
/// The error of a moment depends on the weight, so the solution is repeated.
const ROUNDS: usize = 20;

/// The estimated weight of one part.
#[derive(Clone, Debug, PartialEq)]
pub struct PartWeight {
    pub link: LinkId,
    /// In kilograms, or in proportion to the other parts (see `Weights::scale`).
    pub mass: Option<Estimate>,
    /// Why there is no estimate.
    pub reason: Option<&'static str>,
}

const NO_SHAPE: &str = "the shape of this part is not known";
const NOT_FELT: &str = "no motor feels the weight of this part well enough";

impl Weights {
    /// Estimates the weight of each part that a joint carries, with the shapes of the model
    /// that was given to `solve`.
    pub fn estimated(&self) -> Vec<PartWeight> {
        let middles: Vec<Option<Middle>> = self.links.iter().map(|l| self.middle_of(*l)).collect();
        let (theta, covariance) = self.with_centers(&middles);
        let parts = self.links.iter().zip(&middles).enumerate();
        parts
            .map(|(part, (&link, middle))| {
                let mass = Estimate {
                    value: theta[4 * part],
                    deviation: covariance[(4 * part, 4 * part)].max(0.0).sqrt(),
                };
                if std::env::var("RAW").is_ok() { eprintln!("RAW vol {:.3} l {link:?} {:.3} {:.3} | before {:.3} {:.3} | moments {:.4?}", middle.map_or(0.0, |m| 1000.0*m.volume), mass.value, mass.deviation, self.theta[4*part], self.covariance[(4*part,4*part)].sqrt(), (1..4).map(|k| (self.theta[4*part+k], self.covariance[(4*part+k,4*part+k)].sqrt())).collect::<Vec<_>>()); }
                let sure = mass.value > 0.0 && mass.deviation < SURE * mass.value;
                PartWeight {
                    link,
                    mass: sure.then_some(mass),
                    reason: match (sure, middle) {
                        (true, _) => None,
                        (false, None) => Some(NO_SHAPE),
                        (false, Some(_)) => Some(NOT_FELT),
                    },
                }
            })
            .collect()
    }

    /// The middle of the solid shape of a part in its own frame and the spread of the shape, in
    /// meters.
    pub fn middle(&self, link: LinkId) -> Option<(Vector3<f64>, f64)> {
        self.middle_of(link).map(|m| (m.place, m.spread))
    }

    fn middle_of(&self, link: LinkId) -> Option<Middle> {
        let scale = self.mechanism.millimeters_per_unit.as_ref();
        let meters = scale.map_or(1.0, |scale| scale.value / 1000.0);
        Middle::of(self.mechanism.links[link.0].body.as_ref()?, meters)
    }

    /// The unknowns and their covariance after each known middle was added as evidence.
    fn with_centers(&self, middles: &[Option<Middle>]) -> (DVector<f64>, DMatrix<f64>) {
        let size = self.theta.len();
        let before = self.covariance.view((0, 0), (size, size)).into_owned();
        let known: Vec<(usize, &Middle)> = middles
            .iter()
            .enumerate()
            .filter_map(|(part, middle)| Some((part, middle.as_ref()?)))
            .collect();
        let mut theta = self.theta.clone();
        let mut covariance = before.clone();
        for _ in 0..ROUNDS {
            // The usual weight stands in for a weight that is not known yet.
            let masses = known.iter().map(|&(part, _)| theta[4 * part].abs());
            let usual = masses.sum::<f64>() / known.len().max(1) as f64;
            let mut rows = DMatrix::zeros(3 * known.len(), size);
            let mut errors = DVector::zeros(3 * known.len());
            for (index, &(part, middle)) in known.iter().enumerate() {
                let mass = theta[4 * part].abs().max(0.05 * usual);
                for k in 0..3 {
                    let row = 3 * index + k;
                    rows[(row, 4 * part)] = -middle.place[k];
                    rows[(row, 4 * part + 1 + k)] = 1.0;
                    errors[row] = (OFF * middle.spread * mass).powi(2);
                }
            }
            let across = &before * rows.transpose();
            let total = &rows * &across + DMatrix::from_diagonal(&errors);
            let Some(total) = total.cholesky() else {
                break;
            };
            theta = &self.theta - &across * total.solve(&(&rows * &self.theta));
            covariance = &before - &across * total.solve(&across.transpose());
        }
        (theta, covariance)
    }
}
