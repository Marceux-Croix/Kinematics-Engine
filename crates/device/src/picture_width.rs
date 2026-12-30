//! Compares the width of a picture with the usual one.
//!
//! Limits in pixels are made for the usual width. The same change of focus, and the same error of
//! the network, cover more pixels of a larger picture, so the limits must grow with it.

const USUAL_WIDTH: f64 = 1280.0;

/// How many times the usual width a picture has, at least once. Limits do not get smaller for
/// small pictures, because there the pixels themselves limit how exact a place is.
pub fn times_usual_width(width: usize) -> f64 {
    (width as f64 / USUAL_WIDTH).max(1.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_large_picture_counts_more_and_a_small_one_not_less() {
        assert_eq!([640, 1280, 1920].map(times_usual_width), [1.0, 1.0, 1.5]);
    }
}
