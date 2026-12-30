//! Tells which spots stand still although the picture changes there when a motor swings.
//!
//! The ground under the shadow of the machine gets brighter in both swings of a motor, so it
//! seems to be on the machine. But the spot itself is still there, at the same place. A spot on
//! the machine is found at another place, or it is not found.

use crate::{
    Gray,
    flow::{Patch, follow},
};

/// Least likeness of a spot that is found again, up to 1. It does not depend on the brightness.
const ALIKE: f32 = 0.85;
/// A spot that moves less than this, in pixels, stands still.
const STILL: f32 = 0.5;
/// Autofocus moves it too, by up to this share of its distance from the middle of the picture.
const FOCUS: f32 = 0.002;

/// The pictures in which the spots are looked for.
pub struct Standing {
    first: Vec<Gray>,
    /// Two for each motor, turned one way and then the other.
    moving: Vec<Vec<Gray>>,
}

impl Standing {
    pub fn new(first: &Gray, moving: &[Gray]) -> Self {
        // Only the full size: a spot that stands still is close to where it was.
        let full = |picture: &Gray| picture.clone().pyramid(1);
        Self {
            first: full(first),
            moving: moving.iter().map(full).collect(),
        }
    }

    /// Whether the spot is still at its place after one of the two swings of a motor. The place
    /// has its pixel center at a whole number.
    pub fn stands(&self, spot: &[f32; 2], motor: usize) -> bool {
        let sides = [self.first[0].width, self.first[0].height];
        let away = |place: [f32; 2]| (spot[0] - place[0]).hypot(spot[1] - place[1]);
        let still = STILL + FOCUS * away(sides.map(|side| side as f32 / 2.0));
        let is_there = |way: &Vec<Gray>| {
            let found = follow(&self.first, way, *spot, Patch::at(*spot));
            found.is_some_and(|(patch, alike)| alike > ALIKE && away(patch.place) < still)
        };
        let ways = self.moving.chunks(2).nth(motor).unwrap_or_default();
        ways.iter().any(is_there)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const WIDTH: usize = 160;

    /// Ground with spots, a shadow on its left side, and a machine with spots on its right side.
    /// Both move by some pixels.
    fn picture(shift: usize) -> Gray {
        let spots = |x: usize, y: usize| {
            let (x, y) = (x as f32, y as f32);
            120.0 + 40.0 * (0.31 * x + 0.12 * y).sin() + 40.0 * (0.23 * y - 0.27 * x).cos()
        };
        let value = |index: usize| {
            let (x, y) = (index % WIDTH, index / WIDTH);
            match () {
                () if (40 + shift..55 + shift).contains(&x) => 0.6 * spots(x, y),
                () if x > 90 + shift => spots(x + 50 - shift, y + 7),
                () => spots(x, y),
            }
        };
        Gray {
            width: WIDTH,
            height: 60,
            values: (0..WIDTH * 60).map(value).collect(),
        }
    }

    #[test]
    fn the_ground_under_a_shadow_stands_and_the_machine_does_not() {
        let standing = Standing::new(&picture(30), &[picture(10), picture(55)]);
        assert!(standing.stands(&[77.0, 30.0], 0));
        assert!(!standing.stands(&[140.0, 30.0], 0));
        // A motor that does not exist says nothing.
        assert!(!standing.stands(&[77.0, 30.0], 1));
    }
}
