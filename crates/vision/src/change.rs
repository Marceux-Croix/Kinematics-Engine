//! Finds the pixels at which something else is seen than before.
//!
//! Autofocus changes the size of the picture a little, so a strong edge of a thing that
//! stands still brightens and darkens some pixels. Such a pixel still looks like one of
//! its neighbors, so it does not count.

use crate::Gray;

/// For each width of this many pixels, or a part of it, a picture may shift by one pixel
/// without counting as changed. The same autofocus shifts a larger picture by more pixels. A
/// larger shift would make slow parts near the base of a machine look still.
const WIDTH_OF_SHIFT: usize = 1280;

/// The darkest and the brightest value near each pixel of a picture.
pub struct Usual {
    low: Vec<f32>,
    high: Vec<f32>,
}

impl Usual {
    /// Keeps the range of brightness around each pixel of `picture`.
    pub fn new(picture: &Gray) -> Self {
        let shift = picture.width.div_ceil(WIDTH_OF_SHIFT);
        let near = |pick: fn(f32, f32) -> f32| {
            let across = spread(&picture.values, 1, picture.width, shift, pick);
            spread(&across, picture.width, picture.width, shift, pick)
        };
        Self {
            low: near(f32::min),
            high: near(f32::max),
        }
    }

    /// Whether `other` shows something else at a pixel, by at least `visible` steps of
    /// brightness.
    pub fn differs(&self, other: &Gray, index: usize, visible: f32) -> bool {
        let value = other.values[index];
        value > self.high[index] + visible || value < self.low[index] - visible
    }
}

/// Picks among each value and its neighbors `step` apart, up to `shift` of them to each side. A
/// neighbor across the edge of the picture does not count.
fn spread(
    values: &[f32],
    step: usize,
    width: usize,
    shift: usize,
    pick: fn(f32, f32) -> f32,
) -> Vec<f32> {
    let along = |at: usize, offset: usize| -> Option<f32> {
        let place = (at + offset * step).checked_sub(shift * step)?;
        let same_row = step > 1 || place / width == at / width;
        values.get(place).copied().filter(|_| same_row)
    };
    (0..values.len())
        .map(|at| {
            let near = (0..=2 * shift).filter_map(|offset| along(at, offset));
            near.fold(values[at], pick)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Bright and dark stripes, moved sideways by some pixels.
    fn stripes(width: usize, shift: usize) -> Gray {
        let value = |index: usize| f32::from(u8::from((index % width + shift) % 16 < 8)) * 200.0;
        Gray {
            width,
            height: 8,
            values: (0..width * 8).map(value).collect(),
        }
    }

    /// The share of the pixels that change when the stripes move by `shift`.
    fn changed(width: usize, shift: usize) -> f64 {
        let usual = Usual::new(&stripes(width, 0));
        let other = stripes(width, shift);
        let differs = |index: &usize| usual.differs(&other, *index, 14.0);
        (0..width * 8).filter(differs).count() as f64 / (width * 8) as f64
    }

    #[test]
    fn a_small_shift_of_the_picture_is_no_change_and_a_large_one_is() {
        // The stripe that comes in at the edge of the picture was never seen.
        assert!(changed(40, 1) <= 1.0 / 40.0);
        assert!(changed(40, 8) > 1.0 / 3.0);
    }

    #[test]
    fn a_larger_picture_may_shift_by_more_pixels() {
        assert!(changed(1280, 2) > 0.1);
        assert!(changed(1920, 2) < 0.01);
        assert!(changed(1920, 3) > 0.1);
    }
}
