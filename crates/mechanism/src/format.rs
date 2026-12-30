//! Reads and writes a machine description as versioned JSON text.

use crate::graph::{GraphError, Mechanism};
use serde::{Deserialize, Serialize};
use thiserror::Error;

/// Version number that this program writes into a file and accepts from it.
pub const FORMAT_VERSION: u32 = 1;

/// The file as it is written: the version and the description.
#[derive(Serialize)]
struct FileOut<'a> {
    version: u32,
    mechanism: &'a Mechanism,
}

/// Only the version, read first so that a newer file gives a clear error.
#[derive(Deserialize)]
struct VersionOnly {
    version: u32,
}

/// The rest of the file, read after the version check.
#[derive(Deserialize)]
struct FileIn {
    mechanism: Mechanism,
}

/// Why a description could not be written or read.
#[derive(Debug, Error)]
pub enum FormatError {
    #[error("this is not a mechanism file: {0}")]
    Json(#[from] serde_json::Error),
    #[error("file version {0} is not supported; this program reads version {FORMAT_VERSION}")]
    Version(u32),
    #[error("the mechanism is not valid: {0}")]
    Graph(#[from] GraphError),
}

/// Returns the description as readable JSON text with the format version.
pub fn to_json(mechanism: &Mechanism) -> Result<String, FormatError> {
    Ok(serde_json::to_string_pretty(&FileOut {
        version: FORMAT_VERSION,
        mechanism,
    })?)
}

/// Reads a description from JSON text. Fails on text that is not such a file, on
/// another format version and on a graph that does not pass `Mechanism::validate`.
pub fn from_json(text: &str) -> Result<Mechanism, FormatError> {
    let VersionOnly { version } = serde_json::from_str(text)?;
    if version != FORMAT_VERSION {
        return Err(FormatError::Version(version));
    }
    let FileIn { mechanism } = serde_json::from_str(text)?;
    mechanism.validate()?;
    Ok(mechanism)
}
