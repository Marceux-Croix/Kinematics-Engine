//! Looks for a small patch in a wide area, for points that jumped far. The step by
//! step method fails there on a thin arm, because its coarse patches show more of
//! the still background than of the arm.

use crate::Gray;

/// The search runs in pictures of a quarter of the size.
const LEVEL: usize = 2;
/// Half the width of the patch, in pixels of the small picture.
const REACH: i32 = 3;
/// Farthest move that is searched, in pixels of the small picture.
const WIDEST: i32 = 13;
/// The best place must be this alike.
const ALIKE: f32 = 0.7;

/// How far a patch moved, in pixels of the full picture. Both pictures are given as
/// pyramids.
pub(crate) fn shift(old: &[Gray], new: &[Gray], from: [f32; 2]) -> Option<[f32; 2]> {
    let (old, new) = (old.get(LEVEL)?, new.get(LEVEL)?);
    let scale = (1 << LEVEL) as f32;
    let at = from.map(|value| (value + 0.5) / scale - 0.5);
    let offsets =
        || (-REACH..=REACH).flat_map(|y| (-REACH..=REACH).map(move |x| (x as f32, y as f32)));
    let patch: Vec<f32> = offsets()
        .map(|(x, y)| old.sample(at[0] + x, at[1] + y))
        .collect();
    let patch = normal(patch)?;
    let moves =
        (-WIDEST..=WIDEST).flat_map(|y| (-WIDEST..=WIDEST).map(move |x| [x as f32, y as f32]));
    let inside = |[x, y]: [f32; 2]| {
        let (x, y) = (at[0] + x, at[1] + y);
        x >= 0.0 && y >= 0.0 && x < new.width as f32 && y < new.height as f32
    };
    let (alike, best) = moves
        .filter(|shift| inside(*shift))
        .filter_map(|shift| {
            let place = [at[0] + shift[0], at[1] + shift[1]];
            let there = offsets().map(|(x, y)| new.sample(place[0] + x, place[1] + y));
            let there = normal(there.collect())?;
            let alike: f32 = patch.iter().zip(&there).map(|(a, b)| a * b).sum();
            Some((alike, shift))
        })
        .max_by(|a, b| a.0.total_cmp(&b.0))?;
    (alike > ALIKE).then(|| best.map(|value| value * scale))
}

/// Takes out brightness and contrast. `None` for a patch with no detail.
fn normal(mut patch: Vec<f32>) -> Option<Vec<f32>> {
    let middle = patch.iter().sum::<f32>() / patch.len() as f32;
    patch.iter_mut().for_each(|value| *value -= middle);
    let size = patch.iter().map(|value| value * value).sum::<f32>().sqrt();
    if size < 1.0 {
        return None;
    }
    patch.iter_mut().for_each(|value| *value /= size);
    Some(patch)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A thin bar with marks moves over a still background with marks.
    fn picture(moved: i32) -> Gray {
        let (width, height) = (320, 240);
        let mark = |x: i32, y: i32, seed: i32| {
            let cell =
                (x.div_euclid(6) * 73 + y.div_euclid(6) * 151 + seed).wrapping_mul(2_654_435);
            f32::from((cell >> 8) as u8)
        };
        let values = (0..height as i32)
            .flat_map(|y| (0..width as i32).map(move |x| (x, y)))
            .map(|(x, y)| {
                let on_bar = (100 + moved..130 + moved).contains(&x);
                if on_bar {
                    mark(x - moved, y, 7)
                } else {
                    mark(x, y, 99)
                }
            })
            .collect();
        Gray {
            width,
            height,
            values,
        }
    }

    #[test]
    fn a_far_jump_over_a_still_background_is_found() {
        let (old, new) = (picture(0).pyramid(4), picture(40).pyramid(4));
        let found = shift(&old, &new, [115.0, 120.0]).unwrap();
        assert!(
            (found[0] - 40.0).abs() < 4.0 && found[1].abs() < 4.0,
            "{found:?}"
        );
    }
}
