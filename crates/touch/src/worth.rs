//! How much a contact tells about the axes of the machine.
//!
//! Each contact is one equation: the spot must lie in the plane of the surface. The errors of the
//! joints change it, but also the plane and the spot, which nobody knows. The best set of contacts
//! leaves the least uncertainty about the joints after the plane and the spot are found from the
//! same contacts. This is known as a D-optimal choice for a part of the unknowns.

use crate::machine::Machine;
use mechanism::Mechanism;
use nalgebra::{DMatrix, DVector, Unit, UnitQuaternion, Vector3};

/// Three for the plane and three for the spot.
const NUISANCE: usize = 6;
/// Errors that a learned model usually has: of an axis in radians, and of a place as a share of
/// the size.
const USUAL_AXIS: f64 = 0.02;
const USUAL_PLACE: f64 = 0.01;

/// How the height of the spot above the plane changes with each unknown, in contact errors. The
/// plane and the spot come first.
pub(crate) fn row(machine: &Machine, joints: &[f64], size: f64, error: f64) -> DVector<f64> {
    let place = machine.place(joints).unwrap_or_default();
    let up = machine.direction(joints);
    let of_axes = by_axes(machine, joints);
    // The plane can be tilted by any amount and lie anywhere. The spot is somewhere on the tip.
    let plane = [place.x, place.y, size];
    let spot = [up.x, up.y, up.z].map(|part| 0.1 * size * part);
    let axes = of_axes
        .into_iter()
        .enumerate()
        .map(|(number, slope)| match number % 4 {
            0 | 1 => slope * USUAL_AXIS,
            _ => slope * USUAL_PLACE * size,
        });
    let all: Vec<f64> = plane.into_iter().chain(spot).chain(axes).collect();
    DVector::from_vec(all) / error
}

/// Returns how the height of the tip changes when each axis is tilted (two numbers, for each
/// radian) and shifted (two numbers, for each unit of length).
fn by_axes(machine: &Machine, joints: &[f64]) -> Vec<f64> {
    const LITTLE: f64 = 1e-5;
    let before = machine.height(joints);
    let height = |model: &Mechanism| {
        let place = machine.tip.place(model, joints);
        place.map_or(0.0, |place| (place.z - before) / LITTLE)
    };
    let mut model = machine.model.clone();
    let mut slopes = vec![];
    for (index, position) in joints.iter().enumerate() {
        let kept = model.joints[index].clone();
        let axis = kept.axis.value.normalize();
        let start = if axis.x.abs() < 0.7 {
            Vector3::x()
        } else {
            Vector3::y()
        };
        let first = axis.cross(&start).normalize();
        let sides = [first, axis.cross(&first)];
        for side in sides {
            let turn = UnitQuaternion::from_axis_angle(&Unit::new_normalize(side), LITTLE);
            model.joints[index].axis.value = turn * axis;
            slopes.push(height(&model));
            model.joints[index] = kept.clone();
        }
        for side in sides {
            // The axis moves and the part stays, so the shift counts only through the turn.
            let origin = &mut model.joints[index].origin.value;
            let shift = side * LITTLE;
            let turn = mechanism::joint_motion(&kept, *position).rotation;
            let left = shift - turn * shift;
            origin.translation.vector += origin.rotation * left;
            slopes.push(height(&model));
            model.joints[index] = kept.clone();
        }
    }
    slopes
}

/// What the chosen contacts tell so far.
pub(crate) struct Knowledge {
    /// Covariance of all unknowns, and of the plane and the spot when the joints are exact.
    all: DMatrix<f64>,
    nuisance: DMatrix<f64>,
}

impl Knowledge {
    /// Nothing is known yet but the usual errors, by which the rows are already scaled.
    pub fn new(unknowns: usize) -> Self {
        Self {
            all: DMatrix::identity(unknowns, unknowns),
            nuisance: DMatrix::identity(NUISANCE, NUISANCE),
        }
    }

    /// Returns how much a contact would tell about the joints. More is better.
    pub fn gain(&self, row: &DVector<f64>) -> f64 {
        let own = row.rows(0, NUISANCE);
        let all = (row.transpose() * &self.all * row)[(0, 0)];
        let nuisance = (own.transpose() * &self.nuisance * own)[(0, 0)];
        (1.0 + all).ln() - (1.0 + nuisance).ln()
    }

    /// Counts a contact as made.
    pub fn add(&mut self, row: &DVector<f64>) {
        let own = row.rows(0, NUISANCE).into_owned();
        for (covariance, row) in [(&mut self.all, row), (&mut self.nuisance, &own)] {
            let side = &*covariance * row;
            let weight = 1.0 + row.dot(&side);
            *covariance -= &side * side.transpose() / weight;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::machine::tests::with_machine;

    #[test]
    fn a_contact_tells_less_the_second_time() {
        with_machine(|machine| {
            let at = |bend: f64| row(machine, &[0.1, bend, 1.0, 0.2, 1.0, 0.0], 0.44, 0.002);
            let mut known = Knowledge::new(at(0.8).len());
            for bend in [0.5, 0.6, 0.7, 0.8, 0.9, 1.0] {
                known.add(&at(bend));
            }
            let mut other = at(0.8);
            assert!(known.gain(&other) >= 0.0);
            let before = known.gain(&other);
            known.add(&other);
            assert!(known.gain(&other) < before);
            other = row(machine, &[1.0, 0.3, 1.6, 0.8, 1.0, 0.0], 0.44, 0.002);
            assert!(
                known.gain(&other) > known.gain(&at(0.8)),
                "a new posture tells more"
            );
        });
    }

    /// Turning a machine about an upright axis never changes the height of its tip.
    #[test]
    fn a_shift_of_the_upright_axis_does_not_change_the_height() {
        with_machine(|machine| {
            let slopes = by_axes(machine, &[0.7, 0.8, 1.0, 0.2, 1.0, 0.0]);
            assert!(
                slopes[2].abs() < 1e-6 && slopes[3].abs() < 1e-6,
                "{slopes:?}"
            );
            assert!(
                slopes[4..8].iter().any(|slope| slope.abs() > 0.1),
                "{slopes:?}"
            );
        });
    }
}
