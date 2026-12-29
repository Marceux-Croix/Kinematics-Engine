//! The same machine farther away behind a longer lens, or nearer behind a wider one.
//!
//! The two look nearly alike when the machine turns little. A solution can stay at the wrong
//! distance, so it is started again from others.

use crate::{Fit, init::mean_depth};
use nalgebra::{Translation3, Vector3};

/// Each point keeps its line of sight at the middle depth, and its own relief. All parts go `factor` times as far from the first camera, and its lens gets longer by the
/// same factor. The other cameras see the machine as before.
pub(crate) fn dolly(fit: &Fit, factor: f64) -> Fit {
    let shift = Vector3::z() * mean_depth(fit) * (factor - 1.0);
    let mut fit = Fit {
        covariance: None,
        ..fit.clone()
    };
    fit.lenses[0].focal *= factor;
    for point in fit.points.iter_mut().flatten() {
        *point += shift;
    }
    for screw in &mut fit.screws {
        screw.through += shift;
    }
    for pin in &mut fit.pins {
        pin.axis.through += shift;
    }
    for to_camera in fit.to_camera.iter_mut().skip(1) {
        *to_camera *= Translation3::from(-shift);
    }
    fit
}
