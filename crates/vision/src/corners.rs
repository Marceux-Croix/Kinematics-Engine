//! Finds spots that are easy to follow: brightness changes in two directions
//! there (the minimum eigenvalue test of Shi and Tomasi, 1994).

use crate::Gray;

/// Half the width, in pixels, of the square around a pixel that is examined.
const REACH: usize = 4;
/// A corner with less than this share of the strength of the clearest one is left out.
const FAINT: f32 = 0.01;
/// At least this share of the strength must come from the pixels of the thing itself. At a corner
/// of its own outline that is about half.
const OWN_SHARE: f32 = 0.1;

/// Up to `count` corners, best first, at least `spacing` pixels apart and only where `wanted`
/// is true. The pixels that are `own` must give a fair share of the brightness changes. Where the
/// outline of a thing crosses a stripe behind it, there seems to be a corner, but the edge of
/// the stripe is not the thing's own.
pub fn find_own_corners(
    picture: &Gray,
    wanted: impl Fn(usize, usize) -> bool,
    own: impl Fn(usize, usize) -> bool,
    count: usize,
    spacing: f32,
) -> Vec<[f32; 2]> {
    find(picture, wanted, own, count, spacing, 0.0)
}

/// The same with all brightness changes, without corners that are fainter than `clear`: the sum
/// of the squared brightness changes in the weaker direction.
pub fn find_clear_corners(
    picture: &Gray,
    wanted: impl Fn(usize, usize) -> bool,
    count: usize,
    spacing: f32,
    clear: f32,
) -> Vec<[f32; 2]> {
    find(picture, wanted, |_, _| true, count, spacing, clear)
}

fn find(
    picture: &Gray,
    wanted: impl Fn(usize, usize) -> bool,
    own: impl Fn(usize, usize) -> bool,
    count: usize,
    spacing: f32,
    clear: f32,
) -> Vec<[f32; 2]> {
    let edge = REACH + 2;
    let mut spots: Vec<(f32, usize, usize)> = (edge..picture.height.saturating_sub(edge))
        .flat_map(|y| (edge..picture.width.saturating_sub(edge)).map(move |x| (x, y)))
        .filter(|&(x, y)| wanted(x, y))
        .map(|(x, y)| (strength(picture, |_, _| true, x, y), x, y))
        .collect();
    spots.sort_by(|a, b| b.0.total_cmp(&a.0));
    let weakest = spots
        .first()
        .map_or(0.0, |best| (FAINT * best.0).max(clear));
    let mut kept: Vec<[f32; 2]> = vec![];
    for (all, x, y) in spots {
        if all < weakest || kept.len() == count {
            break;
        }
        let spot = [x as f32, y as f32];
        let far = |other: &[f32; 2]| (spot[0] - other[0]).hypot(spot[1] - other[1]) >= spacing;
        let is_own = || strength(picture, &own, x, y) >= OWN_SHARE * all;
        if kept.iter().all(far) && is_own() {
            kept.push(spot);
        }
    }
    kept
}

/// The weaker of the two directions of change around a pixel, from the pixels that are `own`.
fn strength(picture: &Gray, own: impl Fn(usize, usize) -> bool, x: usize, y: usize) -> f32 {
    let (mut xx, mut xy, mut yy) = (0.0, 0.0, 0.0);
    for row in y - REACH..=y + REACH {
        for column in (x - REACH..=x + REACH).filter(|&column| own(column, row)) {
            let dx = picture.at(column + 1, row) - picture.at(column - 1, row);
            let dy = picture.at(column, row + 1) - picture.at(column, row - 1);
            xx += dx * dx;
            xy += dx * dy;
            yy += dy * dy;
        }
    }
    0.5 * (xx + yy - ((xx - yy).powi(2) + 4.0 * xy * xy).sqrt())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A dark thing with a bright mark at the left, in front of stripes.
    fn picture() -> Gray {
        let value = |index: usize| {
            let (x, y) = (index % 80, index / 80);
            match () {
                () if (15..22).contains(&x) && (25..32).contains(&y) => 90.0,
                () if x < 40 => 30.0,
                () if y % 16 < 8 => 220.0,
                () => 90.0,
            }
        };
        Gray {
            width: 80,
            height: 60,
            values: (0..80 * 60).map(value).collect(),
        }
    }

    #[test]
    fn a_stripe_behind_the_outline_makes_no_corner() {
        let anywhere = |_: usize, _: usize| true;
        let left_of = |end: usize| move |x: usize, _: usize| x < end;
        let all = find_own_corners(&picture(), left_of(43), anywhere, 4, 7.0);
        assert!(all.iter().all(|[x, _]| *x > 30.0), "{all:?}");
        let own = find_own_corners(&picture(), left_of(43), left_of(40), 4, 7.0);
        assert_eq!(own.len(), 4);
        for [x, y] in own {
            assert!(
                (10.0..27.0).contains(&x) && (20.0..37.0).contains(&y),
                "{x} {y}"
            );
        }
    }
}
