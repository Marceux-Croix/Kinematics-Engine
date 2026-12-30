//! The weights of the parts, as far as the motor readings tell them. Joints and links have
//! the numbers of the model, counted from zero.

use serde::{Deserialize, Serialize};

/// The line that stands under every list of weights.
pub const SIMULATION_ONLY: &str =
    "These numbers were tested in simulation only. The accuracy on a real arm is not known.";

/// What a weighing found. It grows while the weighing runs.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Weighing {
    /// The motors report load and no weight was known, so there are no grams, only shares.
    /// The model then gets no weights.
    pub proportions: bool,
    /// The segments (the parts that one joint adds), the farthest first.
    pub segments: Vec<SegmentWeight>,
    /// The estimate for each part. Empty until the weighing ends.
    pub parts: Vec<PartWeighed>,
    /// What a reader of `parts` must know about the numbers. Empty while there are none.
    pub note: String,
}

/// What the readings tell about one segment, or about neighbors that they cannot tell apart.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SegmentWeight {
    /// The joints whose measurements give this entry.
    pub joints: Vec<usize>,
    pub links: Vec<usize>,
    /// The weight of all `links` together, in grams.
    pub grams: Option<f64>,
    /// The usual error of `grams`.
    pub error_grams: Option<f64>,
    /// In proportion only: the share of the weight of all parts, from 0 to 1.
    pub share: Option<f64>,
    /// What is not told, and why.
    pub reason: Option<String>,
}

/// The estimate for one part alone.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PartWeighed {
    pub link: usize,
    pub grams: Option<f64>,
    pub error_grams: Option<f64>,
    /// In proportion only: the share of the weight of all parts, from 0 to 1.
    pub share: Option<f64>,
    pub error_share: Option<f64>,
    /// The value is only a guess. Otherwise it is an estimate. Neither is a measurement.
    pub guess: bool,
    /// Where the value comes from, or why it is only a guess.
    pub reason: String,
}
