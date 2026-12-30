//! The weight of a link and how it is spread.

use crate::Learned;
use nalgebra::{Matrix3, Point3};
use serde::{Deserialize, Serialize};

/// The weight of one link, its center and its resistance against turning. All of it is an
/// estimate, because no camera sees weight.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Weight {
    /// In kilograms. An unknown value is a guess, with the reason.
    pub mass: Learned<f64>,
    /// The center of the weight in the link frame, in the length unit of the model.
    pub center: Point3<f64>,
    /// The moments of inertia about the center, along the axes of the link frame, in
    /// kilograms times square meters.
    pub inertia: Matrix3<f64>,
}

impl Weight {
    /// Whether every number is finite and the values belong to a body that can exist.
    pub(crate) fn is_valid(&self) -> bool {
        let finite = self.mass.value.is_finite()
            && self.center.iter().all(|value| value.is_finite())
            && self.inertia.iter().all(|value| value.is_finite());
        finite && self.mass.value > 0.0 && self.inertia.cholesky().is_some()
    }

    /// What a reader of a robot file must know about the numbers.
    pub(crate) fn remark(&self) -> String {
        let mass = self.mass.value;
        let error = self.mass.deviation;
        let error = error.map_or(String::new(), |e| format!(", usual error {e:.3} kg"));
        let kind = if self.mass.is_known() {
            "estimated"
        } else {
            "guessed"
        };
        format!("weight {kind} from motor readings and shape: {mass:.3} kg{error}")
    }

    /// The center in meters, the mass and the inertia as `xx xy xz yy yz zz`.
    pub(crate) fn numbers(&self, scale: f64) -> ([f64; 3], f64, [f64; 6]) {
        let i = self.inertia;
        let center = self.center.coords * scale;
        (
            center.into(),
            self.mass.value,
            [i.m11, i.m12, i.m13, i.m22, i.m23, i.m33],
        )
    }
}
