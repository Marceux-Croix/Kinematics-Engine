//! The least squares solution of the readings.
//!
//! The unknowns are the four numbers of each part, the newton meters of a load of 1 for each
//! motor whose rated torque is not known, and two small tilts of the up direction. Each
//! unknown has a wide expected size, so that what no reading tells stays at zero instead of
//! taking any value. The solution is repeated, because the weight of a load reading depends
//! on its unit, and the tilt is not linear.

use crate::{
    Error, Estimate, Gravity, Reading, Sample, Scale, Setup, Up, Weights, gravity::GRAVITY,
    weights::null_space,
};
use nalgebra::{DMatrix, DVector, Unit, UnitQuaternion, Vector3};

const ROUNDS: usize = 8;
/// A direction is told when the readings weigh this much more than the expected size.
const TOLD: f64 = 5.0;
/// Least share of a motor's usual torque that is taken as the error of one reading, for
/// friction and play that do not cancel.
const LEAST_ERROR: f64 = 0.01;

/// Finds what the readings tell. Fails when there are none, or for a model with loops.
pub fn solve(setup: &Setup, samples: &[Sample]) -> Result<Weights, Error> {
    let gravity = Gravity::new(setup.mechanism)?;
    let (motors, links) = (gravity.motors(), gravity.links().len());
    if samples.is_empty() {
        return Err(Error::NoSamples);
    }
    if samples.iter().any(|s| s.motor >= motors) {
        return Err(Error::Mismatch);
    }
    let added = added_weight(setup, &gravity)?;
    let rated: Vec<Option<f64>> = (0..motors)
        .map(|m| setup.rated_torque.get(m).copied().flatten())
        .collect();
    let spread = |motor: usize| {
        let loads = samples.iter().filter(|s| s.motor == motor);
        let squares: Vec<f64> = loads
            .filter_map(|s| match s.reading {
                Reading::Load(load) => Some(load * load),
                Reading::Torque(_) => None,
            })
            .collect();
        (!squares.is_empty()).then(|| (squares.iter().sum::<f64>() / squares.len() as f64).sqrt())
    };
    // Without a weight, a torque or a rated torque, one motor gives the unit of all others.
    let scaled = rated.iter().any(Option::is_some)
        || samples
            .iter()
            .any(|s| matches!(s.reading, Reading::Torque(_)))
        || (setup.weight.is_some() && samples.iter().any(|s| s.weighted));
    let reference = (!scaled)
        .then(|| {
            let loaded = (0..motors).filter(|m| spread(*m).is_some());
            loaded.max_by(|a, b| spread(*a).partial_cmp(&spread(*b)).expect("numbers"))
        })
        .flatten();
    let free: Vec<usize> = (0..motors)
        .filter(|&m| spread(m).is_some() && rated[m].is_none() && reference != Some(m))
        .collect();

    let reach = reach(&gravity);
    let length = reach / setup.mechanism.joints.len().max(1) as f64;
    let mut unit: Vec<f64> = (0..motors)
        .map(|m| match (rated[m], spread(m), setup.weight) {
            (Some(rated), ..) => rated,
            (None, Some(spread), Some(weight)) if reference != Some(m) => {
                weight.kilograms * GRAVITY * reach / 2.0 / spread.max(1e-3)
            }
            _ => 1.0,
        })
        .collect();

    let units_at = 4 * links;
    let tilt_at = units_at + free.len();
    let size = tilt_at + 2;
    let side = perpendicular(setup.up.direction);
    let tilted = |tilt: [f64; 2]| {
        let across = side[0] * tilt[0] + side[1] * tilt[1];
        UnitQuaternion::from_scaled_axis(across) * setup.up.direction.normalize()
    };
    let mut x = DVector::<f64>::zeros(size);
    for (i, &m) in free.iter().enumerate() {
        x[units_at + i] = unit[m];
    }
    let mut last = None;
    for _ in 0..ROUNDS {
        let tilt = [x[tilt_at], x[tilt_at + 1]];
        let up = tilted(tilt);
        let value = |s: &Sample| match s.reading {
            Reading::Load(load) => unit[s.motor] * load,
            Reading::Torque(torque) => torque,
        };
        let mut square = vec![(0.0, 0); motors];
        for s in samples {
            square[s.motor].0 += value(s).powi(2);
            square[s.motor].1 += 1;
        }
        let total: f64 = square.iter().map(|s| s.0).sum();
        // A joint that lifts almost nothing must still give "near zero", not "unknown". So the
        // expected size is never below what stands well out of the noise.
        let noise: f64 = samples
            .iter()
            .map(|s| match s.reading {
                Reading::Load(_) => (unit[s.motor] * s.deviation).abs(),
                Reading::Torque(_) => s.deviation,
            })
            .sum::<f64>()
            / samples.len() as f64;
        let usual = (total / samples.len() as f64)
            .sqrt()
            .max(20.0 * noise)
            .max(1e-9);
        let mass = 3.0 * usual / (GRAVITY * length);
        let mass = setup.weight.map_or(mass, |w| mass.max(2.0 * w.kilograms));
        let prior = DVector::from_fn(size, |i, _| {
            if i < units_at {
                if i % 4 == 0 { mass } else { mass * length }
            } else if i < tilt_at {
                100.0 * unit[free[i - units_at]].abs().max(1e-3)
            } else {
                setup.up.deviation.max(1e-9)
            }
        });
        // The model is as wrong as its axes are.
        let axes = setup.mechanism.joints.iter();
        let wrong = axes
            .filter_map(|j| j.axis.deviation)
            .fold(0.0_f64, f64::max);
        let model = LEAST_ERROR.hypot(wrong);

        let mut matrix = DMatrix::zeros(samples.len(), size);
        let mut error = DVector::zeros(samples.len());
        for (row, sample) in samples.iter().enumerate() {
            let m = sample.motor;
            let regressor = gravity.regressor(&sample.joints, up)?;
            let regressor = regressor.row(m).transpose();
            let extra = if sample.weighted {
                added.as_ref()
            } else {
                None
            };
            let all = |theta: &DVector<f64>| extra.map_or(theta.clone(), |e| theta + e);
            let theta = all(&x.rows(0, units_at).into_owned());
            let torque = regressor.dot(&theta);
            let count = square[m].1.max(1) as f64;
            let own = (square[m].0 / count).sqrt().max(0.1 * usual);
            let noise = match sample.reading {
                Reading::Load(_) => unit[m] * sample.deviation,
                Reading::Torque(_) => sample.deviation,
            };
            let sigma = noise.hypot(model * own);
            let free_unit = free.iter().position(|f| *f == m);
            let measured = match (sample.reading, free_unit) {
                (Reading::Load(load), Some(i)) => {
                    matrix[(row, units_at + i)] = -load / sigma;
                    x[units_at + i] * load
                }
                _ => value(sample),
            };
            for i in 0..units_at {
                matrix[(row, i)] = regressor[i] / sigma;
            }
            for k in 0..2 {
                let mut ahead = tilt;
                ahead[k] += 1e-5;
                let next = gravity.regressor(&sample.joints, tilted(ahead))?;
                matrix[(row, tilt_at + k)] =
                    (next.row(m).transpose().dot(&theta) - torque) / 1e-5 / sigma;
            }
            error[row] = (measured - torque) / sigma;
        }
        for column in 0..size {
            matrix.column_mut(column).scale_mut(prior[column]);
        }
        let scaled_x = x.component_div(&prior);
        let normal = matrix.transpose() * &matrix + DMatrix::identity(size, size);
        let toward = matrix.transpose() * &error - &scaled_x;
        let cholesky = normal.cholesky().ok_or(Error::Mismatch)?;
        let step = cholesky.solve(&toward);
        let left = &error - &matrix * &step;
        x += step.component_mul(&prior);
        for (i, &m) in free.iter().enumerate() {
            unit[m] = x[units_at + i];
        }
        last = Some((matrix, cholesky.inverse(), prior, left));
    }
    let (matrix, inverse, prior, left) = last.expect("at least one round");
    // What can be told apart is judged at the solved up direction. Its uncertainty is in the
    // covariance, so it widens the deviations and does not hide sums.
    let untold = null_space(&matrix.columns(0, tilt_at).into_owned(), TOLD);
    let told = size - untold.ncols();
    let freedom = samples.len().saturating_sub(told).max(1) as f64;
    let misfit = (left.norm_squared() / freedom).sqrt();
    let inflation = misfit.max(1.0).powi(2);
    let covariance = DMatrix::from_fn(size, size, |i, j| {
        inflation * prior[i] * inverse[(i, j)] * prior[j]
    });
    let tilt_deviation = (covariance[(tilt_at, tilt_at)] + covariance[(tilt_at + 1, tilt_at + 1)])
        .max(0.0)
        .sqrt()
        / 2.0_f64.sqrt();
    let units = (0..motors)
        .map(|m| {
            spread(m)?;
            let deviation = free.iter().position(|f| *f == m).map_or(0.0, |i| {
                covariance[(units_at + i, units_at + i)].max(0.0).sqrt()
            });
            (deviation < 0.2 * unit[m].abs()).then_some(Estimate {
                value: unit[m],
                deviation,
            })
        })
        .collect();
    let sized = setup.mechanism.millimeters_per_unit.is_some();
    let weighed = setup.weight.is_some() && samples.iter().any(|s| s.weighted);
    let torques = rated.iter().any(Option::is_some)
        || samples
            .iter()
            .any(|s| matches!(s.reading, Reading::Torque(_)));
    Ok(Weights {
        mechanism: setup.mechanism.clone(),
        links: gravity.links().to_vec(),
        theta: x.rows(0, units_at).into_owned(),
        covariance,
        prior,
        untold,
        scale: if weighed || (sized && torques) {
            Scale::Kilograms
        } else {
            Scale::Proportions
        },
        up: Up {
            direction: tilted([x[tilt_at], x[tilt_at + 1]]),
            deviation: tilt_deviation.min(setup.up.deviation),
        },
        up_from_readings: tilt_deviation < 0.5 * setup.up.deviation,
        units,
        misfit,
    })
}

/// The unknowns that the known weight adds to its link.
fn added_weight(setup: &Setup, gravity: &Gravity) -> Result<Option<DVector<f64>>, Error> {
    let Some(weight) = setup.weight else {
        return Ok(None);
    };
    let column = gravity.links().iter().position(|l| *l == weight.link);
    let column = column.ok_or(Error::Mismatch)?;
    let mut added = DVector::zeros(4 * gravity.links().len());
    added[4 * column] = weight.kilograms;
    for k in 0..3 {
        added[4 * column + 1 + k] = weight.kilograms * weight.point[k] * gravity.meters();
    }
    Ok(Some(added))
}

/// Length of the machine: the sum of the steps between its joints.
fn reach(gravity: &Gravity) -> f64 {
    let joints = gravity.mechanism().joints.iter();
    let steps = joints.map(|j| j.origin.value.translation.vector.norm());
    (steps.sum::<f64>() * gravity.meters()).max(1e-3)
}

/// Two unit vectors square to `up` and to each other.
fn perpendicular(up: Vector3<f64>) -> [Vector3<f64>; 2] {
    let up = Unit::new_normalize(up);
    let other = if up.x.abs() < 0.9 {
        Vector3::x()
    } else {
        Vector3::y()
    };
    let first = up.cross(&other).normalize();
    [first, up.cross(&first)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Term;
    use sim::desktop_arm;

    #[test]
    fn solves_exact_torques_and_leaves_the_rest_untold() {
        let mechanism = desktop_arm().mechanism;
        let gravity = Gravity::new(&mechanism).unwrap();
        let truth = DVector::from_fn(24, |i, _| match i % 4 {
            0 => 0.2,
            k => 0.002 * k as f64,
        });
        let samples: Vec<Sample> = (0..40)
            .flat_map(|n| {
                let q: Vec<f64> = (0..6).map(|j| ((n * 7 + j * 3) as f64).sin()).collect();
                let rows = gravity.regressor(&q, Vector3::z()).unwrap() * &truth;
                (0..6)
                    .map(|motor| Sample {
                        joints: q.clone(),
                        motor,
                        reading: Reading::Torque(rows[motor]),
                        deviation: 1e-4,
                        weighted: false,
                    })
                    .collect::<Vec<_>>()
            })
            .collect();
        let setup = Setup {
            mechanism: &mechanism,
            up: Up {
                direction: Vector3::z(),
                deviation: 0.0,
            },
            rated_torque: vec![],
            weight: None,
        };
        let weights = solve(&setup, &samples).unwrap();
        let q = [0.5, -0.4, 0.8, 0.1, 0.9, -0.3];
        let expected = gravity.regressor(&q, Vector3::z()).unwrap() * &truth;
        for (got, want) in weights.torques(&q).unwrap().iter().zip(expected.iter()) {
            assert!((got.value - want).abs() < 0.01, "{got:?} {want}");
        }
        // No torque depends on the mass of one part alone on this arm.
        let last = *weights.links.last().unwrap();
        assert!(weights.combination(&[(last, Term::Mass, 1.0)]).is_none());
        assert!(!weights.combinations().is_empty());
        assert!(matches!(solve(&setup, &[]), Err(Error::NoSamples)));
    }
}
