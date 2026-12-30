//! The usual error of a followed place, which the calculations need to tell a real movement
//! from a wrong place.
//!
//! The network looks at a copy of each picture that always has the same small size. One of its
//! pixels covers more pixels of a larger picture, so the same error is larger there.

use device::{Camera, times_usual_width};

/// The usual error in a picture of the usual width, in pixels.
const ERROR: f64 = 0.4;

/// The usual error in pixels for pictures from these cameras. The widest picture counts. In
/// smaller pictures than usual the error does not fall, because the sharp places are limited by
/// the pixels.
pub fn usual_error(cameras: &[Box<dyn Camera>]) -> f64 {
    let widths = cameras.iter().map(|camera| camera.info().width);
    usual_error_at(widths.max().unwrap_or(0))
}

/// The usual error in pixels for pictures of this width.
pub fn usual_error_at(width: u32) -> f64 {
    ERROR * times_usual_width(width as usize)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_error_grows_with_the_picture_but_does_not_fall() {
        assert!(usual_error_at(1920) > 1.4 * ERROR);
        assert_eq!([640, 1280].map(usual_error_at), [ERROR; 2]);
        assert_eq!(usual_error(&[]), ERROR);
    }
}
