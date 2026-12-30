//! Finds the pixels at which something else is seen than before.
//!
//! Autofocus changes the size of the picture a little, so a strong edge of a thing that
//! stands still brightens and darkens some pixels. Such a pixel still looks like one of
//! its neighbors, so it does not count.

use crate::Gray;

/// A picture may shift by this many pixels without counting as changed. A larger value
/// makes slow parts near the base of a machine look still.
const SHIFT: usize = 1;

/// The darkest and the brightest value near each pixel of a picture.
pub struct Usual {
    low: Vec<f32>,
    high: Vec<f32>,
}

impl Usual {
    /// Keeps the range of brightness around each pixel of `picture`.
    pub fn new(picture: &Gray) -> Self {
        let near = |pick: fn(f32, f32) -> f32| {
            let across = spread(&picture.values, 1, picture.width, pick);
            spread(&across, picture.width, picture.width, pick)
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

/// Picks among each value and its neighbors `step` apart. A neighbor across the edge of
/// the picture does not count.
fn spread(values: &[f32], step: usize, width: usize, pick: fn(f32, f32) -> f32) -> Vec<f32> {
    let along = |at: usize, offset: usize| -> Option<f32> {
        let place = (at + offset * step).checked_sub(SHIFT * step)?;
        let same_row = step > 1 || place / width == at / width;
        values.get(place).copied().filter(|_| same_row)
    };
    (0..values.len())
        .map(|at| {
            let near = (0..=2 * SHIFT).filter_map(|offset| along(at, offset));
            near.fold(values[at], pick)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    const WIDTH: usize = 40;

    /// Bright and dark stripes, moved sideways by some pixels.
    fn stripes(shift: usize) -> Gray {
        let value = |index: usize| f32::from(u8::from((index % WIDTH + shift) % 16 < 8)) * 200.0;
        Gray {
            width: WIDTH,
            height: 8,
            values: (0..WIDTH * 8).map(value).collect(),
        }
    }

    fn changed(other: &Gray) -> usize {
        let usual = Usual::new(&stripes(0));
        let differs = |index: &usize| usual.differs(other, *index, 14.0);
        (0..WIDTH * 8).filter(differs).count()
    }

    #[test]
    fn a_small_shift_of_the_picture_is_no_change_and_a_large_one_is() {
        // The stripe that comes in at the edge of the picture was never seen.
        assert!(changed(&stripes(1)) <= 8);
        assert!(changed(&stripes(8)) > WIDTH * 8 / 3);
    }
}
