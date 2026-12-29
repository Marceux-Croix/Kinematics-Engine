//! The present answer of a running learning, for a display.

use estimator::{Fit, Observations};

/// What the learner understands between two moves. It is not a result: later moves can change
/// all of it, the number of joints included.
pub struct Draft<'a> {
    pub fit: &'a Fit,
    pub seen: &'a Observations,
    /// The present view of each camera, as an index of the cameras in `seen`.
    pub views: &'a [usize],
}
