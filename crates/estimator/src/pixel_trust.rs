//! Tells how much too sure of itself the statistics of the pixels is.
//!
//! The covariance treats the errors of all pixels as independent. But a point that slips on a
//! smooth surface slips in a similar way in many pictures, and its neighbors with it. Thousands
//! of pixels then say no more than a few. The parts of the data show this: with independent
//! errors, the axes from two halves of the data are about as far apart as the covariance says.
//! With slips they are farther apart.
//!
//! A measured fact must be weighed against what the pixels really know. With a fixed large
//! weight, true contacts with 1 mm error made machines worse whose pixels were good, because the
//! solver then followed the errors of the contacts.

use crate::{Fit, model::SCREW_SIZE};

/// The square of the largest angle between the axis from all data and those from four halves of it,
/// as a multiple of the variance of the axis, when the errors are independent.
const BY_CHANCE: f64 = 2.0;

/// Returns how many times larger the true variance of the axes is than the covariance of the fit
/// says. It is the middle value over the joints and at least 1. The fit must have its
/// `disagreement`.
pub(crate) fn overstated(fit: &Fit) -> f64 {
    let Some(covariance) = &fit.covariance else {
        return 1.0;
    };
    let ratio = |joint: usize| {
        let start = fit.screw_start(joint);
        debug_assert!(start + SCREW_SIZE <= covariance.nrows());
        let told = covariance[(start, start)] + covariance[(start + 1, start + 1)];
        let seen = fit.direction_apart(joint).powi(2) / BY_CHANCE;
        (told > 0.0 && seen.is_finite()).then_some(seen / told)
    };
    let joints = (0..fit.screws.len()).filter(|&joint| fit.solved[joint] && !fit.is_passive(joint));
    let mut ratios: Vec<f64> = joints.filter_map(ratio).collect();
    ratios.sort_by(f64::total_cmp);
    ratios
        .get(ratios.len() / 2)
        .map_or(1.0, |middle| middle.max(1.0))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_arm::{JOINTS, arm};
    use nalgebra::DMatrix;

    #[test]
    fn parts_far_apart_show_that_the_pixels_are_too_sure() {
        let mut fit = arm();
        let size = fit.shared_size();
        assert_eq!(overstated(&fit), 1.0);
        fit.covariance = Some(DMatrix::identity(size, size) * 1e-6);
        fit.disagreement = vec![1e-3; JOINTS];
        assert_eq!(overstated(&fit), 1.0);
        fit.disagreement = vec![0.0, 0.02, 0.02, 0.02, f64::INFINITY];
        assert!((overstated(&fit) - 100.0).abs() < 1e-6);
    }
}
