//! The camera interface.

use crate::DeviceError;
use serde::{Deserialize, Serialize};
use std::time::Duration;

/// What a camera says about itself: a name and the picture size. The lens and the position are
/// never reported, because the program has to learn them.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct CameraInfo {
    /// Name for the user and for the session record.
    pub name: String,
    /// Picture width in pixels.
    pub width: u32,
    /// Picture height in pixels.
    pub height: u32,
}

/// One picture from a camera.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Frame {
    /// Width in pixels, the same as `CameraInfo::width`.
    pub width: u32,
    /// Height in pixels, the same as `CameraInfo::height`.
    pub height: u32,
    /// Time since the backend started. A later picture has a later time.
    pub time: Duration,
    /// Red, green and blue bytes of each pixel, row by row from the top left: `width * height * 3`
    /// bytes.
    pub rgb: Vec<u8>,
}

/// One camera.
///
/// An implementation must give pictures of the size that `info` states, with times that increase.
/// `conformance::check_camera` checks this.
pub trait Camera: Send {
    /// Returns the name and the picture size. The answer does not change.
    fn info(&self) -> CameraInfo;

    /// Takes one new picture, which can block until the camera has one.
    ///
    /// Fails with `DeviceError::Lost` when the camera gives no picture.
    fn capture(&mut self) -> Result<Frame, DeviceError>;
}
