//! One webcam as a `device::Camera`.

use crate::{
    capture::{Capture, Timing},
    source::Source,
};
use device::{Camera, CameraInfo, DeviceError, Frame};
use std::time::{Duration, Instant};

/// Pictures that are tried before a camera with broken ones is taken as lost.
const TRIES: u32 = 4;

pub(crate) struct Webcam {
    info: CameraInfo,
    capture: Capture,
    warning: Option<String>,
    /// Frame times count from here.
    began: Instant,
    last: Duration,
}

impl Webcam {
    /// Starts the camera that `open` gives, and waits until it has settled.
    pub(crate) fn start(
        name: String,
        began: Instant,
        timing: Timing,
        open: impl FnOnce() -> Result<Box<dyn Source>, String> + Send + 'static,
    ) -> Result<Self, DeviceError> {
        let failed = |why| DeviceError::Lost(format!("webcam {name}: {why}"));
        let (capture, started) = Capture::start(timing, open).map_err(failed)?;
        let [width, height] = started.size;
        Ok(Self {
            warning: started.locks.warning(&name),
            info: CameraInfo {
                name,
                width,
                height,
            },
            capture,
            began,
            last: Duration::ZERO,
        })
    }

    /// What the user should know about the settings that could not be locked.
    pub(crate) fn warning(&self) -> Option<&str> {
        self.warning.as_deref()
    }
}

impl Camera for Webcam {
    fn info(&self) -> CameraInfo {
        self.info.clone()
    }

    fn capture(&mut self) -> Result<Frame, DeviceError> {
        let lost = |why| DeviceError::Lost(format!("webcam {}: {why}", self.info.name));
        let size = [self.info.width, self.info.height];
        // A transfer over USB can spoil single pictures, so the next ones are tried too.
        let mut tries = 1;
        let (arrived, rgb) = loop {
            let (arrived, pixels) = self.capture.after_now().map_err(lost)?;
            match pixels.to_rgb(size) {
                Ok(rgb) => break (arrived, rgb),
                Err(why) if tries == TRIES => return Err(lost(why)),
                Err(_) => tries += 1,
            }
        };
        // Later than the picture before, also where the system's clock is coarse.
        let time = arrived
            .saturating_duration_since(self.began)
            .max(self.last + Duration::from_nanos(1));
        self.last = time;
        Ok(Frame {
            width: size[0],
            height: size[1],
            time,
            rgb,
        })
    }
}

#[cfg(test)]
mod tests;
