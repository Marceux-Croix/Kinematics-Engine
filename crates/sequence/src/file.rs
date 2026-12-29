//! The versioned JSON file of a motion sequence.

use mechanism::Mechanism;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use thiserror::Error;

pub const FORMAT_VERSION: u32 = 1;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Sequence {
    pub name: String,
    /// Fingerprint of the model that the sequence was made with.
    pub model: String,
    pub steps: Vec<Step>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Step {
    pub name: String,
    #[serde(flatten)]
    pub action: Action,
}

/// Poses are motor positions, so they mean the same after the arm is learned
/// again. Places depend on the model.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "do", rename_all = "snake_case")]
pub enum Action {
    Pose {
        motors: BTreeMap<String, f64>,
    },
    /// Brings the tip to a place in the root frame, in the units of the model.
    Tip {
        place: [f64; 3],
    },
    /// Brings several tips to their places at once.
    Tips {
        targets: Vec<TipTarget>,
    },
    /// Follows a path that a person showed. Each point has one position per motor.
    Path {
        motors: Vec<String>,
        points: Vec<Vec<f64>>,
        seconds: f64,
    },
    Gripper {
        open: bool,
    },
    Wait {
        seconds: f64,
    },
    /// Does the `last` steps before this one again, `times` more times.
    Repeat {
        last: usize,
        times: u32,
    },
}

/// The place that one tip must reach. Tips are numbered from zero, in the order
/// that the model gives them.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct TipTarget {
    pub tip: usize,
    pub place: [f64; 3],
}

#[derive(Debug, Error)]
pub enum FormatError {
    #[error("this is not a sequence file: {0}")]
    Json(#[from] serde_json::Error),
    #[error("file version {0} is not supported; this program reads version {FORMAT_VERSION}")]
    Version(u32),
}

#[derive(Serialize)]
struct FileOut<'a> {
    version: u32,
    sequence: &'a Sequence,
}

#[derive(Deserialize)]
struct VersionOnly {
    version: u32,
}

#[derive(Deserialize)]
struct FileIn {
    sequence: Sequence,
}

pub fn to_json(sequence: &Sequence) -> Result<String, FormatError> {
    Ok(serde_json::to_string_pretty(&FileOut {
        version: FORMAT_VERSION,
        sequence,
    })?)
}

pub fn from_json(text: &str) -> Result<Sequence, FormatError> {
    let VersionOnly { version } = serde_json::from_str(text)?;
    if version != FORMAT_VERSION {
        return Err(FormatError::Version(version));
    }
    let FileIn { sequence } = serde_json::from_str(text)?;
    Ok(sequence)
}

/// A short code that changes when the learned joints change (FNV-1a hash).
pub fn fingerprint(model: &Mechanism) -> String {
    let joints: Vec<_> = model
        .joints
        .iter()
        .map(|joint| (&joint.origin.value, &joint.axis.value, joint.parent))
        .collect();
    let text = serde_json::to_string(&joints).expect("joints are plain data");
    let hash = text.bytes().fold(0xcbf2_9ce4_8422_2325_u64, |hash, byte| {
        (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3)
    });
    format!("{hash:016x}")
}
