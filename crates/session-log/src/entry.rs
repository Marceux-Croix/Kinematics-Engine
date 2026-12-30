//! What one line of the log holds.

use device::{CameraInfo, MotorId, MotorInfo, MotorState};
use serde::{Deserialize, Serialize};
use std::{io, time::Duration};
use thiserror::Error;

/// Version of the session format.
pub const VERSION: u32 = 1;

/// One line of the log: an event and its time.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Entry {
    /// Time since the session started.
    pub time: Duration,
    /// What happened.
    #[serde(flatten)]
    pub event: Event,
}

/// The kinds of entry.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "event", rename_all = "snake_case")]
pub enum Event {
    /// Always the first entry: the format version and the devices.
    Started {
        version: u32,
        motors: Vec<MotorInfo>,
        cameras: Vec<CameraInfo>,
    },
    /// A motor was told to go to `position`, in radians.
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
    /// The machine stopped, with the reason in words for the user.
    Stopped {
        reason: String,
    },
    /// Output of a named module, such as a learned mechanism.
    Result {
        module: String,
        value: serde_json::Value,
    },
}

/// Why a session cannot be written or read.
#[derive(Debug, Error)]
pub enum LogError {
    /// A file cannot be made, read or written.
    #[error("the session files cannot be used: {0}")]
    File(#[from] io::Error),
    /// A full line is not an entry. `line` counts from 1.
    #[error("line {line} of the session is damaged: {source}")]
    Damaged {
        line: usize,
        source: serde_json::Error,
    },
    /// The first entry is not `Started`.
    #[error("the session does not begin with a start entry")]
    NoStart,
    /// Written in another format version. Holds that version.
    #[error("the session has version {0}, which this program cannot read")]
    Version(u32),
    /// The entry is not a picture, or its pixels are not all in the picture file.
    #[error("a picture is missing from the picture file")]
    MissingPicture,
}
