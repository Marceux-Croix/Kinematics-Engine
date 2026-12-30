//! The JSON file of a motion sequence. The file states its format version.

use mechanism::Mechanism;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use thiserror::Error;

/// Version of the file format that this program writes and reads.
pub const FORMAT_VERSION: u32 = 1;

/// A list of steps that the arm carries out in order.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Sequence {
    /// Name that the user gave.
    pub name: String,
    /// Fingerprint of the model that the sequence was made with.
    pub model: String,
    pub steps: Vec<Step>,
}

/// One step of a sequence.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Step {
    /// Name that the user gave.
    pub name: String,
    /// What the step does.
    #[serde(flatten)]
    pub action: Action,
}

/// What a step does. Poses are motor positions, so they mean the same after the arm is learned
/// again. Places depend on the model (the learned description of the machine).
///
/// `Pose` moves to motor positions in radians, by motor name. A motor that is not named stays.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "do", rename_all = "snake_case")]
pub enum Action {
    Pose {
        motors: BTreeMap<String, f64>,
    },
    /// Brings the tip (the end of the arm) to a place in the root frame (the coordinates fixed to
    /// the base of the machine), in the length unit of the model.
    Tip {
        place: [f64; 3],
    },
    /// Brings several tips to their places at once.
    Tips {
        targets: Vec<TipTarget>,
    },
    /// Follows a path that a person showed. Each point has one position in radians per motor, in
    /// the order of `motors`. `seconds` is the time that the person took.
    Path {
        motors: Vec<String>,
        points: Vec<Vec<f64>>,
        seconds: f64,
    },
    /// Opens or closes the gripper (the part that holds things).
    Gripper {
        open: bool,
    },
    /// Stands still for this time.
    Wait {
        seconds: f64,
    },
    /// Does the `last` steps before this one again, `times` more times.
    Repeat {
        last: usize,
        times: u32,
    },
}

/// The place that one tip must reach. Tips are numbered from zero, in the order that the model
/// gives them.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct TipTarget {
    pub tip: usize,
    /// Place in the root frame (the coordinates fixed to the base of the machine), in the length
    /// unit of the model.
    pub place: [f64; 3],
}

/// Why a sequence file cannot be read or written.
#[derive(Debug, Error)]
pub enum FormatError {
    /// Not JSON of the expected form.
    #[error("this is not a sequence file: {0}")]
    Json(#[from] serde_json::Error),
    /// The file has another format version. Holds that version.
    #[error("file version {0} is not supported; this program reads version {FORMAT_VERSION}")]
    Version(u32),
}

/// The file as it is written.
#[derive(Serialize)]
struct FileOut<'a> {
    version: u32,
    sequence: &'a Sequence,
}

/// Reads only the version, which is checked before the rest.
#[derive(Deserialize)]
struct VersionOnly {
    version: u32,
}

/// The file as it is read.
#[derive(Deserialize)]
struct FileIn {
    sequence: Sequence,
}

/// Writes a sequence as the text of a sequence file.
pub fn to_json(sequence: &Sequence) -> Result<String, FormatError> {
    Ok(serde_json::to_string_pretty(&FileOut {
        version: FORMAT_VERSION,
        sequence,
    })?)
}

/// Reads the text of a sequence file. Fails for another format version or text that is not a
/// sequence.
pub fn from_json(text: &str) -> Result<Sequence, FormatError> {
    let VersionOnly { version } = serde_json::from_str(text)?;
    if version != FORMAT_VERSION {
        return Err(FormatError::Version(version));
    }
    let FileIn { sequence } = serde_json::from_str(text)?;
    Ok(sequence)
}

/// Returns a short code that changes when the learned joints change: a hash (FNV-1a) of where each
/// joint is, the direction of its axis and the part that it hangs on.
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
