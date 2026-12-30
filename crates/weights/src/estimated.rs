//! An estimate of the weight of each part alone, from what the motors tell and from the shape.
//!
//! The readings tell moments (weight times the place of the center) and sums over neighbors, but
//! mostly not the weight of one part. The solid shape gives two guesses: the center of the weight
//! is near the middle of the shape, and parts of the same volume weigh about the same. Both
//! assume even material, so they enter as extra evidence with wide errors, and the result is an
//! estimate, not a measurement.

use crate::{Estimate, Scale, Weights, middle::Middle};
use mechanism::{Learned, LinkId, Mechanism, Weight};
use nalgebra::{DMatrix, DVector, Vector3};

/// Usual distance between the center of the weight and the middle of the shape, along one
/// direction, as a share of the spread of the shape. From published data of two real arms.
const OFF: f64 = 0.35;
/// Usual difference of the weight of a part from the one that its volume gives when all parts
/// have the same density, as a share of it. From the same data.
const UNEVEN: f64 = 0.6;
/// A weight is known when its deviation is under this share of it.
const SURE: f64 = 0.5;
/// The error of a moment depends on the weight, so the solution is repeated.
const ROUNDS: usize = 20;

/// The estimated weight of one part.
#[derive(Clone, Debug, PartialEq)]
pub struct PartWeight {
    pub link: LinkId,
    /// In kilograms, or in proportion to the other parts (see `Weights::scale`). `None` without
    /// any value above zero.
    pub mass: Option<Estimate>,
    /// The center of the weight in the frame of the part, in meters.
    pub center: Vector3<f64>,
    /// Why the weight is not known well enough to show it. The value is then only a guess.
    pub doubt: Option<&'static str>,
}

const NO_SHAPE: &str = "the shape of this part is not known";
const NOT_FELT: &str = "no motor feels the weight of this part well enough";

impl Weights {
    /// Estimates the weight of each part that a joint carries, with the shapes of the model
    /// that was given to `solve`.
    pub fn estimated(&self) -> Vec<PartWeight> {
        let middles: Vec<Option<Middle>> = self.links.iter().map(|l| self.middle_of(*l)).collect();
        let (theta, covariance) = self.with_shapes(&middles);
        let parts = self.links.iter().zip(&middles).enumerate();
        parts
            .map(|(part, (&link, middle))| {
                let mass = Estimate {
                    value: theta[4 * part],
                    deviation: covariance[(4 * part, 4 * part)].max(0.0).sqrt(),
                };
                let sure = mass.deviation < SURE * mass.value;
                PartWeight {
                    link,
                    center: theta.fixed_rows::<3>(4 * part + 1) / mass.value,
                    mass: (mass.value > 0.0).then_some(mass),
                    doubt: match (sure, middle) {
                        (true, _) => None,
                        (false, None) => Some(NO_SHAPE),
                        (false, Some(_)) => Some(NOT_FELT),
                    },
                }
            })
            .collect()
    }

    /// Writes the estimated weights into a model with the same parts. Only parts with a solid
    /// shape get one, and only when the scale is kilograms and the model has its real size.
    pub fn give(&self, mechanism: &mut Mechanism) {
        mechanism
            .links
            .iter_mut()
            .for_each(|link| link.weight = None);
        let Some(size) = mechanism.millimeters_per_unit.as_ref() else {
            return;
        };
        let meters = size.value / 1000.0;
        if self.scale != Scale::Kilograms {
            return;
        }
        for part in self.estimated() {
            let (Some(mass), Some(middle)) = (part.mass, self.middle_of(part.link)) else {
                continue;
            };
            let mut learned = Learned::estimated(mass.value, mass.deviation);
            if let Some(doubt) = part.doubt {
                learned = Learned::unknown(mass.value, doubt);
                learned.deviation = Some(mass.deviation);
            }
            mechanism.links[part.link.0].weight = Some(Weight {
                mass: learned,
                center: (part.center / meters).into(),
                inertia: middle.inertia(mass.value),
            });
        }
    }

    /// The middle of the solid shape of a part in its own frame and the spread of the shape, in
    /// meters.
    pub fn middle(&self, link: LinkId) -> Option<(Vector3<f64>, f64)> {
        self.middle_of(link).map(|m| (m.place, m.spread()))
    }

    fn middle_of(&self, link: LinkId) -> Option<Middle> {
        let scale = self.mechanism.millimeters_per_unit.as_ref();
        let meters = scale.map_or(1.0, |scale| scale.value / 1000.0);
        Middle::of(self.mechanism.links[link.0].body.as_ref()?, meters)
    }

    /// The unknowns and their covariance after the shapes were added as evidence.
    fn with_shapes(&self, middles: &[Option<Middle>]) -> (DVector<f64>, DMatrix<f64>) {
        let size = self.theta.len();
        let known: Vec<(usize, &Middle)> = middles
            .iter()
            .enumerate()
            .filter_map(|(part, middle)| Some((part, middle.as_ref()?)))
            .collect();
        let count = known.len().max(1) as f64;
        let volume = known.iter().map(|(_, m)| m.volume).sum::<f64>() / count;
        // One more unknown: the weight of a part of the mean volume. It is free.
        let widest = self.prior.rows(0, size).amax();
        let mut start = DVector::zeros(size + 1);
        start.rows_mut(0, size).copy_from(&self.theta);
        let mut before = DMatrix::zeros(size + 1, size + 1);
        let told = self.covariance.view((0, 0), (size, size));
        before.view_mut((0, 0), (size, size)).copy_from(&told);
        before[(size, size)] = (10.0 * widest).powi(2);
        let mut theta = start.clone();
        let mut covariance = before.clone();
        for _ in 0..ROUNDS {
            // The usual weight stands in for a weight that is not known yet.
            let masses = known.iter().map(|&(part, _)| theta[4 * part].abs());
            let usual = masses.sum::<f64>() / count;
            let mut rows = DMatrix::zeros(4 * known.len(), size + 1);
            let mut errors = DVector::zeros(4 * known.len());
            for (index, &(part, middle)) in known.iter().enumerate() {
                let mass = theta[4 * part].abs().max(0.05 * usual);
                let at = 4 * index;
                rows[(at, 4 * part)] = 1.0;
                rows[(at, size)] = -middle.volume / volume;
                errors[at] = (UNEVEN * mass).powi(2);
                for k in 0..3 {
                    rows[(at + 1 + k, 4 * part)] = -middle.place[k];
                    rows[(at + 1 + k, 4 * part + 1 + k)] = 1.0;
                    errors[at + 1 + k] = (OFF * middle.spread() * mass).powi(2);
                }
            }
            let across = &before * rows.transpose();
            let total = &rows * &across + DMatrix::from_diagonal(&errors);
            let Some(total) = total.cholesky() else {
                break;
            };
            theta = &start - &across * total.solve(&(&rows * &start));
            covariance = &before - &across * total.solve(&across.transpose());
        }
        (theta, covariance)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Gravity, Reading, Sample, Setup, Up, middle::tests::block, solve};
    use sim::desktop_arm;

    const DENSITY: f64 = 400.0;

    /// The weights of an arm made of blocks of one material, from exact torques.
    fn weigh(shapes: bool) -> (Vec<f64>, Weights) {
        let mut mechanism = desktop_arm().mechanism;
        for link in &mut mechanism.links {
            let (start, end, radius) = link.shape[0];
            let low = start.inf(&end) - Vector3::repeat(radius);
            let sides = (end - start).abs() + Vector3::repeat(2.0 * radius);
            link.body = Some(block(low.coords.into(), sides.into()));
        }
        let gravity = Gravity::new(&mechanism).unwrap();
        let shape = |link: &LinkId| {
            let body = mechanism.links[link.0].body.as_ref().unwrap();
            Middle::of(body, gravity.meters()).unwrap()
        };
        let middles: Vec<Middle> = gravity.links().iter().map(shape).collect();
        let masses: Vec<f64> = middles.iter().map(|m| DENSITY * m.volume).collect();
        let parts = middles.iter().zip(&masses);
        let truth = parts.flat_map(|(m, mass)| {
            let moment = m.place * *mass;
            [*mass, moment.x, moment.y, moment.z]
        });
        let truth = DVector::from_vec(truth.collect());
        let mut samples = vec![];
        for n in 0..40 {
            let joints: Vec<f64> = (0..6).map(|j| ((n * 7 + j * 3) as f64).sin()).collect();
            let torques = gravity.regressor(&joints, Vector3::z()).unwrap() * &truth;
            samples.extend((0..6).map(|motor| Sample {
                joints: joints.clone(),
                motor,
                reading: Reading::Torque(torques[motor]),
                deviation: 1e-3,
                weighted: false,
            }));
        }
        let mut model = mechanism.clone();
        if !shapes {
            model.links.iter_mut().for_each(|link| link.body = None);
        }
        let setup = Setup {
            mechanism: &model,
            up: Up {
                direction: Vector3::z(),
                deviation: 0.0,
            },
            rated_torque: vec![],
            weight: None,
        };
        (masses, solve(&setup, &samples).unwrap())
    }

    #[test]
    fn parts_of_one_material_get_their_weight() {
        let (truth, weights) = weigh(true);
        let found = weights.estimated();
        for (true_mass, part) in truth.iter().zip(&found) {
            let mass = part.mass.unwrap();
            assert!(
                (mass.value - true_mass).abs() < 0.15 * true_mass,
                "{part:?}"
            );
            assert!(mass.deviation > 0.1 * true_mass, "{part:?}");
        }
        assert!(found.iter().filter(|part| part.doubt.is_none()).count() >= 3);
    }

    #[test]
    fn a_model_gets_the_weights_with_centers_in_its_own_unit() {
        let (truth, weights) = weigh(true);
        let mut model = weights.mechanism.clone();
        weights.give(&mut model);
        model.validate().unwrap();
        assert!(model.links[0].weight.is_none());
        for (link, true_mass) in model.links[1..].iter().zip(truth) {
            let weight = link.weight.as_ref().unwrap();
            assert!((weight.mass.value / true_mass - 1.0).abs() < 0.15);
            let (start, end, radius) = link.shape[0];
            let away = (weight.center - nalgebra::center(&start, &end)).norm();
            assert!(away < radius, "{away} from the middle");
        }
        model.millimeters_per_unit = None;
        weights.give(&mut model);
        assert!(model.links.iter().all(|link| link.weight.is_none()));
    }

    #[test]
    fn without_shapes_no_weight_is_known() {
        for part in weigh(false).1.estimated() {
            assert_eq!(part.doubt, Some(NO_SHAPE));
        }
    }
}
