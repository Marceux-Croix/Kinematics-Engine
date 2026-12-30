//! A camera whose pictures also go to the session record.

use device::{Camera, CameraInfo, DeviceError, Frame};

/// A camera that hands some of its pictures to `tell`.
pub struct RecordedCamera {
    pub camera: Box<dyn Camera>,
    /// Each look takes several pictures of the same thing. One of them is enough.
    pub every: usize,
    /// Pictures taken so far.
    pub taken: usize,
    pub tell: Box<dyn Fn(&Frame) + Send>,
}

impl Camera for RecordedCamera {
    fn info(&self) -> CameraInfo {
        self.camera.info()
    }

    fn capture(&mut self) -> Result<Frame, DeviceError> {
        let frame = self.camera.capture()?;
        if self.taken.is_multiple_of(self.every) {
            (self.tell)(&frame);
        }
        self.taken += 1;
        Ok(frame)
    }
}
