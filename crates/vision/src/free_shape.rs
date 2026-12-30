//! What the search for a patch found out about its shape, and how the place depends on it.
//!
//! What goes in: the patch in the first picture and where it was found in the new one. What
//! comes out: the turn and stretch that fitted best, and how far the place moves when the patch
//! must have another shape. On a corner or near an edge, a wrong stretch and a wrong place can
//! look as good as the right ones. Whoever learns the true shape later can then correct the
//! place without the pictures.

use crate::{
    Gray,
    flow::{Patch, offsets, solve, spot, weight},
};

/// The turn and stretch of a patch that was found, with their effect on its place.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FreeShape {
    /// The turn and stretch as `[a, b, c, d]`: the offset `(x, y)` from the center goes to
    /// `(a x + b y, c x + d y)`.
    pub shape: [f64; 4],
    /// How the place across and down changes with each number of the shape, in pixels.
    pull: [[f64; 4]; 2],
}

impl FreeShape {
    /// Measures a patch that was found. `None` for a patch with no detail.
    pub(crate) fn measure(first: &Gray, new: &Gray, from: [f32; 2], patch: &Patch) -> Option<Self> {
        const PLACE: usize = 4;
        const SHAPE: usize = 4;
        // The equations of `flow::refine`, divided into place with light, and shape.
        let mut own = [[0.0; PLACE]; PLACE];
        let mut both = [[0.0; SHAPE]; PLACE];
        for (x, y) in offsets() {
            let (px, py) = spot(patch, x, y);
            let was = first.sample(from[0] + x, from[1] + y);
            let [dx, dy] = new.slope(px, py);
            let place = [dx, dy, -was, -1.0].map(f64::from);
            let shape = [dx * x, dx * y, dy * x, dy * y].map(f64::from);
            for (i, effect) in place.iter().enumerate() {
                let effect = weight(x, y) * effect;
                for (sum, other) in own[i].iter_mut().zip(&place) {
                    *sum += effect * other;
                }
                for (sum, other) in both[i].iter_mut().zip(&shape) {
                    *sum += effect * other;
                }
            }
        }
        let mut pull = [[0.0; SHAPE]; 2];
        for number in 0..SHAPE {
            let mut right = both.map(|row| -row[number]);
            let answer = solve(&mut own.clone(), &mut right, PLACE)?;
            pull[0][number] = answer[0];
            pull[1][number] = answer[1];
        }
        Some(Self {
            shape: patch.shape.map(f64::from),
            pull,
        })
    }

    /// How far the place moves, in pixels, when the patch has this shape instead. This is exact
    /// only for a small change of the shape.
    pub fn shift_to(&self, shape: &[f64; 4]) -> [f64; 2] {
        self.pull.map(|pull| {
            let change = shape.iter().zip(&self.shape).map(|(new, old)| new - old);
            pull.iter().zip(change).map(|(pull, by)| pull * by).sum()
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::flow::follow;

    /// A bright corner whose tip is at `tip`. Its lower side leans by `lean`.
    fn corner(tip: [f32; 2], lean: f32) -> Gray {
        let (width, height) = (80, 80);
        let soft = |distance: f32| 1.0 / (1.0 + (-1.5 * distance).exp());
        let value = |x: f32, y: f32| {
            let (x, y) = (x - tip[0], y - tip[1]);
            60.0 + 120.0 * soft(x) * soft(y - lean * x)
        };
        let places = (0..height).flat_map(|y| (0..width).map(move |x| (x as f32, y as f32)));
        Gray {
            width,
            height,
            values: places.map(|(x, y)| value(x, y)).collect(),
        }
    }

    #[test]
    fn the_true_shape_brings_the_place_back() {
        let from = [37.0, 37.0];
        let (first, new) = (corner([40.0, 40.0], 0.0), corner([40.0, 40.0], 0.0));
        let wrong = Patch {
            place: from,
            shape: [1.06, 0.0, 0.0, 1.06],
        };
        // With a shape that is held at a wrong value, the best place is wrong too.
        let pull = FreeShape::measure(&first, &new, from, &Patch::at(from)).unwrap();
        let [across, down] = pull.shift_to(&wrong.shape.map(f64::from));
        // The tip is 3 pixels from the center, so 6% more size moves the center back by 0.18.
        assert!((across + 0.18).abs() < 0.05, "{across}");
        assert!((down + 0.18).abs() < 0.05, "{down}");
        assert_eq!(pull.shift_to(&pull.shape), [0.0; 2]);
    }

    #[test]
    fn a_measured_patch_gives_the_shape_that_was_found() {
        let from = [40.0, 40.0];
        let (first, new) = (corner([40.0, 40.0], 0.0), corner([42.0, 41.0], 0.1));
        let (first, new) = (first.pyramid(1), new.pyramid(1));
        let (patch, _) = follow(&first, &new, from, Patch::at([41.5, 41.0])).unwrap();
        let found = FreeShape::measure(&first[0], &new[0], from, &patch).unwrap();
        assert_eq!(found.shape, patch.shape.map(f64::from));
    }
}
