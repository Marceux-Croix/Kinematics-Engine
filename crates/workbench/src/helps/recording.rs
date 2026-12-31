//! What a learning run leaves for the helps: all that was seen, and how to read it.

use crate::part_shapes::Albums;
use estimator::Observations;
use serde::{Deserialize, Serialize};

/// The data of a learning run.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Recording {
    /// The motor positions of every look and the places of every followed point. The first
    /// look is at the start position.
    pub seen: Observations,
    /// The names of the motors, in the order of the positions in `seen`.
    pub motors: Vec<String>,
    /// Usual tracking error in pixels.
    pub noise: f64,
    /// The present view of each camera, as a camera number of `seen`.
    pub views: Vec<usize>,
    /// The motors that only count their steps and whose lost steps the pictures would not show.
    /// Their joints stay unknown.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub unsure: Vec<String>,
    /// The pictures, for the shapes of the parts. They are not stored.
    #[serde(skip)]
    pub albums: Albums,
}

impl Recording {
    /// The motor positions of the start position.
    pub fn start(&self) -> &[f64] {
        &self.seen.motors[0]
    }
}
