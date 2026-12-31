//! The average picture of a machine that rests.

use device::{Camera, DeviceError};
use vision::{Gray, average};

/// Pictures thrown away first. A webcam can give an old one, from before the machine came to rest.
const OLD: usize = 2;

/// The average of `count` pictures, all from after the call. It blocks while it takes them.
pub fn resting_picture(camera: &mut impl Camera, count: usize) -> Result<Gray, DeviceError> {
    for _ in 0..OLD {
        camera.capture()?;
    }
    let frames: Result<Vec<_>, _> = (0..count).map(|_| camera.capture()).collect();
    Ok(average(&frames?))
}

#[cfg(test)]
mod tests {
    use super::*;
    use device::{CameraInfo, Frame};
    use std::time::Duration;

    /// Gives bright pictures from before the move, and then dark ones.
    struct Late(usize);

    impl Camera for Late {
        fn info(&self) -> CameraInfo {
            unimplemented!("not asked")
        }

        fn capture(&mut self) -> Result<Frame, DeviceError> {
            let is_old = self.0 > 0;
            self.0 = self.0.saturating_sub(1);
            Ok(Frame {
                time: Duration::ZERO,
                width: 1,
                height: 1,
                rgb: vec![if is_old { 200 } else { 0 }; 3],
            })
        }
    }

    #[test]
    fn old_pictures_do_not_count() {
        let picture = resting_picture(&mut Late(2), 3).unwrap();
        assert_eq!(picture.values, [0.0]);
    }
}
