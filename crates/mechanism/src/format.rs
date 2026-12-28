//! The versioned JSON file format.

use crate::graph::{GraphError, Mechanism};
use serde::{Deserialize, Serialize};
use thiserror::Error;

pub const FORMAT_VERSION: u32 = 1;

#[derive(Serialize)]
struct FileOut<'a> {
    version: u32,
    mechanism: &'a Mechanism,
}

#[derive(Deserialize)]
struct VersionOnly {
    version: u32,
}

#[derive(Deserialize)]
struct FileIn {
    mechanism: Mechanism,
}

#[derive(Debug, Error)]
pub enum FormatError {
    #[error("this is not a mechanism file: {0}")]
    Json(#[from] serde_json::Error),
    #[error("file version {0} is not supported; this program reads version {FORMAT_VERSION}")]
    Version(u32),
    #[error("the mechanism is not valid: {0}")]
    Graph(#[from] GraphError),
}

pub fn to_json(mechanism: &Mechanism) -> Result<String, FormatError> {
    Ok(serde_json::to_string_pretty(&FileOut {
        version: FORMAT_VERSION,
        mechanism,
    })?)
}

pub fn from_json(text: &str) -> Result<Mechanism, FormatError> {
    let VersionOnly { version } = serde_json::from_str(text)?;
    if version != FORMAT_VERSION {
        return Err(FormatError::Version(version));
    }
    let FileIn { mechanism } = serde_json::from_str(text)?;
    mechanism.validate()?;
    Ok(mechanism)
}
