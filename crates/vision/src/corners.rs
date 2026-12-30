//! Finds spots that are easy to follow: brightness changes in two directions
//! there (the minimum eigenvalue test of Shi and Tomasi, 1994).

use crate::Gray;

/// Half the width, in pixels, of the square around a pixel that is examined.
const REACH: usize = 4;

/// Up to `count` corners, best first, at least `spacing` pixels apart and only
/// where `wanted` is true.
pub fn find_corners(
    picture: &Gray,
    wanted: impl Fn(usize, usize) -> bool,
    count: usize,
    spacing: f32,
) -> Vec<[f32; 2]> {
    find_clear_corners(picture, wanted, count, spacing, 0.0)
}

/// The same, without corners that are fainter than `clear`: the sum of the squared
/// brightness changes in the weaker direction.
pub fn find_clear_corners(
    picture: &Gray,
    wanted: impl Fn(usize, usize) -> bool,
    count: usize,
    spacing: f32,
    clear: f32,
) -> Vec<[f32; 2]> {
    let edge = REACH + 2;
    let mut spots: Vec<(f32, usize, usize)> = (edge..picture.height.saturating_sub(edge))
        .flat_map(|y| (edge..picture.width.saturating_sub(edge)).map(move |x| (x, y)))
        .filter(|&(x, y)| wanted(x, y))
        .map(|(x, y)| (strength(picture, x, y), x, y))
        .collect();
    spots.sort_by(|a, b| b.0.total_cmp(&a.0));
    let weakest = spots.first().map_or(0.0, |best| (0.01 * best.0).max(clear));
    let mut kept: Vec<[f32; 2]> = vec![];
    for (strength, x, y) in spots {
        if strength < weakest || kept.len() == count {
            break;
        }
        let spot = [x as f32, y as f32];
        let far = |other: &[f32; 2]| (spot[0] - other[0]).hypot(spot[1] - other[1]) >= spacing;
        if kept.iter().all(far) {
            kept.push(spot);
        }
    }
    kept
}

/// The weaker of the two directions of change around a pixel.
fn strength(picture: &Gray, x: usize, y: usize) -> f32 {
    let (mut xx, mut xy, mut yy) = (0.0, 0.0, 0.0);
    for row in y - REACH..=y + REACH {
        for column in x - REACH..=x + REACH {
            let dx = picture.at(column + 1, row) - picture.at(column - 1, row);
            let dy = picture.at(column, row + 1) - picture.at(column, row - 1);
            xx += dx * dx;
            xy += dx * dy;
            yy += dy * dy;
        }
    }
    0.5 * (xx + yy - ((xx - yy).powi(2) + 4.0 * xy * xy).sqrt())
}
