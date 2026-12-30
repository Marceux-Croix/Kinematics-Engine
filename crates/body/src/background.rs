//! The picture without the machine, made from many pictures with it.

use crate::{
    album::Album,
    behind::{Reach, TILE},
    parallel,
};

/// The learned capsules are thinner than the parts. For the background, everything near them
/// counts as covered: this many times their radius, and this share of the machine's size more.
const WIDER: f64 = 1.3;
const MORE: f64 = 0.02;
/// Brightness steps to each side that belong to one value. A webcam has a noise of about 3
/// steps after the pictures are made smaller, so this is twice the noise.
const SAME: usize = 6;
/// Fewest pictures in which a place must be free of the machine.
const FEWEST: u32 = 5;
/// Least share of those pictures that must agree. The others may show a shadow or a person.
const AGREE: f32 = 0.6;

/// The usual brightness of each pixel without the machine. `None` where the machine is always
/// near, or where the brightness changes by itself.
pub(crate) struct Background {
    pub values: Vec<Option<f32>>,
    /// The usual noise of one pixel, in steps of brightness.
    pub noise: f32,
}

/// Calculates the background of an album. The learned machine says where to look.
pub(crate) fn background(album: &Album, reach: &Reach) -> Background {
    let covered = parallel::each(&album.pages, |page| {
        let depths = reach.depths(&page.positions, WIDER, MORE);
        depths
            .iter()
            .map(|depth| depth.is_finite())
            .collect::<Vec<bool>>()
    });
    let columns = reach.tiles()[0];
    let rows: Vec<usize> = (0..album.height).collect();
    let done = parallel::each(&rows, |&y| {
        let pixel = |x: usize| {
            let tile = y / TILE * columns + x / TILE;
            let pages = album.pages.iter().zip(&covered);
            let free = pages.filter(|(_, covered)| !covered[tile]);
            usual(free.map(|(page, _)| page.values[y * album.width + x]))
        };
        (0..album.width).map(pixel).collect::<Vec<_>>()
    });
    let usual: Vec<Option<[f32; 2]>> = done.into_iter().flatten().collect();
    let mut spreads: Vec<f32> = usual.iter().flatten().map(|[_, spread]| *spread).collect();
    spreads.sort_by(f32::total_cmp);
    Background {
        noise: spreads
            .get(spreads.len() / 2)
            .copied()
            .unwrap_or(0.0)
            .max(1.0),
        values: usual
            .iter()
            .map(|usual| usual.map(|[value, _]| value))
            .collect(),
    }
}

/// The most common value and the spread around it. `None` when there are too few values or too
/// few of them agree.
fn usual(values: impl Iterator<Item = u8>) -> Option<[f32; 2]> {
    let mut counts = [0_u32; 256];
    let mut all = 0;
    for value in values {
        counts[usize::from(value)] += 1;
        all += 1;
    }
    let near = |middle: usize| middle.saturating_sub(SAME)..(middle + SAME + 1).min(256);
    let count = |middle: usize| counts[near(middle)].iter().sum::<u32>();
    let mut best = (0, 0);
    for middle in 0..256 {
        let count = count(middle);
        if count > best.0 {
            best = (count, middle);
        }
    }
    if all < FEWEST || (best.0 as f32) < AGREE * all as f32 {
        return None;
    }
    let sum = |term: &dyn Fn(f32) -> f32| {
        let parts = near(best.1).map(|value| counts[value] as f32 * term(value as f32));
        parts.sum::<f32>() / best.0 as f32
    };
    let mean = sum(&|value| value);
    Some([mean, sum(&|value| (value - mean).powi(2)).sqrt()])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_shadow_in_some_pictures_does_not_count() {
        let values = [200, 202, 199, 160, 201, 198, 161, 200];
        let [mean, spread] = usual(values.into_iter()).unwrap();
        assert!((mean - 200.0).abs() < 0.5 && spread < 2.0);
    }

    #[test]
    fn a_place_that_flickers_or_is_seldom_free_is_unknown() {
        assert!(usual([10, 60, 110, 160, 210, 60, 110].into_iter()).is_none());
        assert!(usual([50; 4].into_iter()).is_none());
    }
}
