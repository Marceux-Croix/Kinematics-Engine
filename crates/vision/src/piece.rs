//! A small square of a picture around one place, to look at the place again later.
//!
//! A learning run takes a few hundred pictures, and all of them together need too much memory.
//! The squares around the followed points need about a tenth of it.

use crate::{
    Gray,
    flow::{Patch, REACH, spot},
};

/// Pixels from the middle of a square to its sides. A patch fits in, stretched by a quarter and
/// up to 9 pixels from the middle.
const HALF: usize = 19;
/// Steps of the stored brightness for each step of a picture. The average of several pictures
/// has values between the whole ones.
const FINE: f32 = 128.0;

/// A square cut out of a picture. At the border of the picture it is smaller.
#[derive(Clone, Debug)]
pub struct Piece {
    /// The pixel of the picture at the top left corner.
    corner: [usize; 2],
    size: [usize; 2],
    values: Vec<u16>,
}

impl Piece {
    /// Cuts out the square around a place, which is in pixels from the top left corner of the
    /// picture. For a place outside the picture, this is a square at its border.
    pub fn cut(picture: &Gray, around: [f64; 2]) -> Self {
        let sides = [picture.width, picture.height];
        // A number below zero becomes zero here.
        let middle = [0, 1].map(|axis| (around[axis] as usize).min(sides[axis] - 1));
        let corner = middle.map(|at| at.saturating_sub(HALF));
        let end = [0, 1].map(|axis| (middle[axis] + HALF + 1).min(sides[axis]));
        let row = |y: usize| {
            let start = y * picture.width;
            picture.values[start + corner[0]..start + end[0]].iter()
        };
        Self {
            corner,
            size: [end[0] - corner[0], end[1] - corner[1]],
            values: (corner[1]..end[1])
                .flat_map(row)
                .map(|value| (value * FINE).round() as u16)
                .collect(),
        }
    }

    /// The square as a picture of its own.
    pub(crate) fn open(&self) -> Gray {
        let [width, height] = self.size;
        Gray {
            width,
            height,
            values: self.values.iter().map(|v| f32::from(*v) / FINE).collect(),
        }
    }

    /// The place in the opened square, with pixel centers at whole numbers.
    pub(crate) fn inside(&self, place: [f64; 2]) -> [f32; 2] {
        [0, 1].map(|axis| (place[axis] - self.corner[axis] as f64 - 0.5) as f32)
    }

    /// The place in the picture for a place in the opened square.
    pub(crate) fn outside(&self, place: [f32; 2]) -> [f64; 2] {
        [0, 1].map(|axis| f64::from(place[axis]) + 0.5 + self.corner[axis] as f64)
    }

    /// Whether the square holds the whole patch.
    pub(crate) fn holds(&self, patch: &Patch) -> bool {
        let reach = REACH as f32;
        let corners = [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)];
        corners.iter().all(|(x, y)| {
            let (x, y) = spot(patch, x * reach, y * reach);
            let is_in = |at: f32, size: usize| at >= 0.0 && at <= size as f32 - 1.0;
            is_in(x, self.size[0]) && is_in(y, self.size[1])
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn picture() -> Gray {
        let places = (0..60).flat_map(|y| (0..80).map(move |x| (x, y)));
        Gray {
            width: 80,
            height: 60,
            values: places.map(|(x, y)| x as f32 + 0.5 * y as f32).collect(),
        }
    }

    #[test]
    fn a_piece_shows_the_same_as_its_picture() {
        let picture = picture();
        for around in [[40.3, 30.8], [2.0, 58.0], [79.9, 0.1], [-5.0, 90.0]] {
            let piece = Piece::cut(&picture, around);
            let open = piece.open();
            let [x, y] = piece.outside([3.0, 4.0]);
            assert_eq!(open.at(3, 4), picture.at(x as usize, y as usize));
            assert_eq!(piece.inside([x, y]), [3.0, 4.0]);
        }
    }

    #[test]
    fn a_patch_near_the_side_is_not_held() {
        let piece = Piece::cut(&picture(), [40.5, 30.5]);
        let at = |x: f64| Patch::at(piece.inside([x, 30.5]));
        assert!(piece.holds(&at(40.5)) && piece.holds(&at(52.0)));
        assert!(!piece.holds(&at(53.0)));
    }
}
