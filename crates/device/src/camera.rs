//! The camera interface.

use crate::DeviceError;
use serde::{Deserialize, Serialize};
use std::time::Duration;

/// Only the picture size is known. The lens and the position are never reported,
/// because the program has to learn them.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct CameraInfo {
    pub name: String,
    pub width: u32,
    pub height: u32,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Frame {
    pub width: u32,
    pub height: u32,
    /// Time since the backend started.
    pub time: Duration,
    /// Red, green and blue bytes, row by row from the top left.
    pub rgb: Vec<u8>,
}

pub trait Camera: Send {
    fn info(&self) -> CameraInfo;

    /// Takes one new picture.
    fn capture(&mut self) -> Result<Frame, DeviceError>;
}
