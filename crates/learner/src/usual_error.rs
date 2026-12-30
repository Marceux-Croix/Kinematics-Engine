//! The usual error of a followed place, which the calculations need to tell a real movement
//! from a wrong place.
//!
//! The network looks at a copy of each picture that always has the same small size. One of its
//! pixels covers more pixels of a larger picture, so the same error is larger there.

use device::Camera;

/// The usual error in a picture of `USUAL_WIDTH`, in pixels.
const ERROR: f64 = 0.4;
const USUAL_WIDTH: f64 = 1280.0;

/// The usual error in pixels for pictures from these cameras. The widest picture counts. In
/// smaller pictures than usual the error does not fall, because the sharp places are limited by
/// the pixels.
pub fn usual_error(cameras: &[Box<dyn Camera>]) -> f64 {
    let widths = cameras.iter().map(|camera| camera.info().width);
    ERROR * larger(widths.max().unwrap_or(0))
}

/// How many times the usual width a picture has, at least once.
fn larger(width: u32) -> f64 {
    (f64::from(width) / USUAL_WIDTH).max(1.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_error_grows_with_the_picture_but_does_not_fall() {
        assert_eq!([640, 1280, 1920].map(larger), [1.0, 1.0, 1.5]);
        assert_eq!(usual_error(&[]), ERROR);
    }
}
