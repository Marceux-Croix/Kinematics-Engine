//! Finds a patch again when its turn and stretch are known already.
//!
//! What goes in: the pieces of two pictures around a point, and where and in which shape the
//! patch should be in the second one. What comes out: its exact place, and how exact it is. Only
//! the place, the brightness and the contrast are searched, so near an edge a wrong stretch can
//! no longer stand in for a wrong place.

use crate::{
    flow::{Patch, SPREAD, likeness, refine},
    piece::Piece,
};

/// The place lies at most this far from the expected one, in pixels.
const FARTHEST: f64 = 5.0;
/// Least likeness to the first picture, up to 1.
const ALIKE: f32 = 0.80;
/// The spread of the weights for the second search, which looks only at the middle of the patch.
const NARROW: f32 = 12.0;

/// The blur of a patch that looks the same as before. The next two numbers are the shift (in
/// pixels) between the two searches and the lack of likeness that each add as much again. In
/// 88 000 places on the last two parts of six simulated arms, the usual error grew with both,
/// from 0.1 to 2.2 pixels, and this sum follows it.
const LEAST_BLUR: f64 = 0.42;
const SHIFT: f64 = 0.2;
const UNLIKE: f64 = 0.04;
/// The largest blur of a place that was found.
const MOST_BLUR: f64 = 4.2;

/// Where a patch was found.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Held {
    /// In pixels, from the top left corner of the picture.
    pub place: [f64; 2],
    /// How many times less exact than a usual sharp place it is. It may be less than 1.
    pub blur: f64,
}

/// Looks for the patch around `from` in `first` again in `now`. It should be at `expected` and
/// have this shape: the offset `(x, y)` from its center goes to `(a x + b y, c x + d y)` for the
/// shape `[a, b, c, d]`. `None` when nothing near there looks like it.
pub fn find_held(
    first: &Piece,
    from: [f64; 2],
    now: &Piece,
    expected: [f64; 2],
    shape: &[f64; 4],
) -> Option<Held> {
    let [a, b, c, d] = *shape;
    let guess = Patch {
        place: now.inside(expected),
        shape: shape.map(|value| value as f32),
    };
    // A surface that faces away from the camera would be seen from behind.
    if a * d - b * c <= 0.0 || !now.holds(&guess) {
        return None;
    }
    let (old, new, from) = (first.open(), now.open(), first.inside(from));
    let search = |start: Patch, spread: f32| {
        let mut found = start;
        refine(&old, &new, from, &mut found, false, spread)?;
        now.holds(&found).then_some(found)
    };
    let found = search(guess, SPREAD)?;
    let alike = likeness(&old, &new, from, &found);
    let place = now.outside(found.place);
    if alike <= ALIKE || distance(place, expected) >= FARTHEST {
        return None;
    }
    // Something in the patch that moves in another way, such as the wall behind the part, pulls
    // a wide search and a narrow one to different places.
    let shift = search(found, NARROW).map_or(f64::INFINITY, |narrow| {
        distance(now.outside(narrow.place), place)
    });
    let blur = LEAST_BLUR * (1.0 + shift / SHIFT + f64::from(1.0 - alike) / UNLIKE);
    Some(Held {
        place,
        blur: blur.min(MOST_BLUR),
    })
}

fn distance(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Gray;

    const LEVEL: [f64; 4] = [1.0, 0.0, 0.0, 1.0];

    /// Brightness that changes both ways, made `size` times as large around (40, 40) and moved
    /// by `shift`. Right of `wall`, it stays where it was.
    fn picture(size: f32, shift: f32, wall: f32) -> Gray {
        let value = |x: f32, y: f32| {
            let (x, y) = match x < wall {
                true => ((x - 40.0 - shift) / size, (y - 40.0) / size),
                false => (x - 40.0, y - 40.0),
            };
            128.0 + 50.0 * (0.31 * x + 0.12 * y).sin() + 50.0 * (0.23 * y - 0.27 * x).cos()
        };
        let places = (0..80).flat_map(|y| (0..80).map(move |x| (x as f32, y as f32)));
        Gray {
            width: 80,
            height: 80,
            values: places.map(|(x, y)| value(x, y)).collect(),
        }
    }

    /// Looks for the patch around the middle with this shape, from a place beside the right one.
    fn find(now: &Gray, shape: &[f64; 4]) -> Option<Held> {
        let from = [40.5, 40.5];
        let first = Piece::cut(&picture(1.0, 0.0, 99.0), from);
        find_held(&first, from, &Piece::cut(now, from), [43.0, 41.5], shape)
    }

    #[test]
    fn the_patch_is_found_exactly_with_the_right_shape() {
        let held = find(&picture(1.1, 3.0, 99.0), &[1.1, 0.0, 0.0, 1.1]).unwrap();
        assert!(distance(held.place, [43.5, 40.5]) < 0.05, "{held:?}");
        assert!(held.blur < 0.7, "{held:?}");
    }

    #[test]
    fn a_patch_that_does_not_move_as_one_is_less_exact() {
        let whole = find(&picture(1.0, 3.0, 99.0), &LEVEL).unwrap();
        let torn = find(&picture(1.0, 3.0, 47.0), &LEVEL).unwrap();
        assert!(torn.blur > 1.5 * whole.blur, "{torn:?} {whole:?}");
    }

    #[test]
    fn what_looks_different_or_faces_away_is_not_found() {
        let flat = Gray {
            values: vec![90.0; 80 * 80],
            ..picture(1.0, 0.0, 99.0)
        };
        assert_eq!(find(&flat, &LEVEL), None);
        assert_eq!(find(&picture(1.0, 3.0, 99.0), &[-1.0, 0.0, 0.0, 1.0]), None);
    }
}
