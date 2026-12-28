//! What one line of the log holds.

use device::{CameraInfo, MotorId, MotorInfo, MotorState};
use serde::{Deserialize, Serialize};
use std::{io, time::Duration};
use thiserror::Error;

pub const VERSION: u32 = 1;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Entry {
    /// Time since the session started.
    pub time: Duration,
    #[serde(flatten)]
    pub event: Event,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "event", rename_all = "snake_case")]
pub enum Event {
    /// Always the first entry.
    Started {
        version: u32,
        motors: Vec<MotorInfo>,
        cameras: Vec<CameraInfo>,
    },
    Goal {
        motor: MotorId,
        position: f64,
    },
    Motors {
        states: Vec<MotorState>,
    },
    /// The pixels are in the picture file, `bytes` long from `offset`.
    Picture {
        camera: usize,
        width: u32,
        height: u32,
        offset: u64,
        bytes: u64,
    },
    Stopped {
        reason: String,
    },
    /// Output of a named module, such as a learned mechanism.
    Result {
        module: String,
        value: serde_json::Value,
    },
}

#[derive(Debug, Error)]
pub enum LogError {
    #[error("the session files cannot be used: {0}")]
    File(#[from] io::Error),
    #[error("line {line} of the session is damaged: {source}")]
    Damaged {
        line: usize,
        source: serde_json::Error,
    },
    #[error("the session does not begin with a start entry")]
    NoStart,
    #[error("the session has version {0}, which this program cannot read")]
    Version(u32),
    #[error("a picture is missing from the picture file")]
    MissingPicture,
}
