//! The solid shape of a link, as found from pictures.

use nalgebra::Point3;
use serde::{Deserialize, Serialize};

/// The solid shape of one link, in the link frame and in the length unit of the model. It is
/// a little larger than the real part.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Body {
    /// Corners of the closed surface.
    pub corners: Vec<Point3<f64>>,
    /// Three corner numbers each, counterclockwise when seen from outside.
    pub triangles: Vec<[usize; 3]>,
    /// For each triangle, whether a camera saw past the part there. Elsewhere the real part can
    /// be much smaller.
    pub seen: Vec<bool>,
    /// Capsules that together hold the whole solid: two end points and a radius each.
    pub capsules: Vec<(Point3<f64>, Point3<f64>, f64)>,
}

impl Body {
    /// Whether every corner number exists, each triangle has its `seen` mark and every number
    /// is finite.
    pub(crate) fn is_valid(&self) -> bool {
        let finite = |place: &Point3<f64>| place.iter().all(|value| value.is_finite());
        let exists = |corner: &usize| *corner < self.corners.len();
        let whole = |(start, end, radius): &(Point3<f64>, Point3<f64>, f64)| {
            finite(start) && finite(end) && radius.is_finite()
        };
        self.seen.len() == self.triangles.len()
            && self.triangles.iter().flatten().all(exists)
            && self.corners.iter().all(finite)
            && self.capsules.iter().all(whole)
    }
}
