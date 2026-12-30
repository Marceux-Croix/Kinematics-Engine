//! Sharpens rough places at the full size of the picture. A neural tracker finds the right
//! place on the machine, but it looks at a smaller picture.

use crate::{
    FreeShape, Gray,
    flow::{Patch, follow},
    neighbors::{guess, supported},
};

/// The sharp place lies at most this far from the rough one, in pixels.
const FARTHEST: f32 = 5.0;
/// Least likeness to the first picture, up to 1.
const ALIKE: f32 = 0.80;
/// Picture sizes that are used: full and half.
const LEVELS: usize = 2;

/// A place that was made sharp, with pixel centers at whole numbers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sharp {
    pub place: [f32; 2],
    /// The turn and stretch that were found together with the place.
    pub shape: Option<FreeShape>,
}

/// Compares each picture with the first one.
pub struct Sharpener {
    first: Vec<Gray>,
    starts: Vec<[f32; 2]>,
}

impl Sharpener {
    /// `starts` are the points in the first picture, with pixel centers at whole numbers.
    pub fn new(first: Gray, starts: Vec<[f32; 2]>) -> Self {
        Self {
            first: first.pyramid(LEVELS),
            starts,
        }
    }

    /// The points of the first picture that are looked for.
    pub fn starts(&self) -> &[[f32; 2]] {
        &self.starts
    }

    /// The sharp place of each point, or `None` where the picture there does not look like
    /// the start of the point.
    pub fn sharpen(&self, picture: Gray, rough: &[Option<[f32; 2]>]) -> Vec<Option<Sharp>> {
        let new = picture.pyramid(LEVELS);
        let pairs: Vec<_> = self
            .starts
            .iter()
            .zip(rough)
            .filter_map(|(start, place)| Some((*start, (*place)?)))
            .collect();
        let sharp = self.starts.iter().zip(rough).map(|(start, place)| {
            let place = (*place)?;
            let shape = guess(*start, &pairs).map_or(Patch::at(place).shape, |patch| patch.shape);
            let (patch, alike) = follow(&self.first, &new, *start, Patch { place, shape })?;
            let moved = (patch.place[0] - place[0]).hypot(patch.place[1] - place[1]);
            (alike > ALIKE && moved < FARTHEST).then(|| Sharp {
                place: patch.place,
                shape: FreeShape::measure(&self.first[0], &new[0], *start, &patch),
            })
        });
        let mut sharp: Vec<Option<Sharp>> = sharp.collect();
        let kept: Vec<usize> = (0..sharp.len()).filter(|&i| sharp[i].is_some()).collect();
        let pairs: Vec<_> = kept
            .iter()
            .filter_map(|&index| Some((self.starts[index], sharp[index]?.place)))
            .collect();
        for (index, keeps) in kept.into_iter().zip(supported(&pairs)) {
            if !keeps {
                sharp[index] = None;
            }
        }
        sharp
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Spots of several sizes, moved to the right by `shift` pixels.
    fn picture(shift: f32) -> Gray {
        let (width, height) = (160, 120);
        let value = |x: f32, y: f32| {
            let (x, y) = (x - shift, y);
            128.0 + 50.0 * (0.31 * x + 0.12 * y).sin() + 50.0 * (0.23 * y - 0.17 * x).cos()
        };
        let places = (0..height).flat_map(|y| (0..width).map(move |x| (x as f32, y as f32)));
        Gray {
            width,
            height,
            values: places.map(|(x, y)| value(x, y)).collect(),
        }
    }

    #[test]
    fn a_rough_place_becomes_sharp() {
        let starts = vec![[60.0, 60.0], [70.0, 50.0], [55.0, 72.0]];
        let sharpener = Sharpener::new(picture(0.0), starts.clone());
        let rough: Vec<_> = starts
            .iter()
            .map(|[x, y]| Some([x + 11.0, y + 1.0]))
            .collect();
        let sharp = sharpener.sharpen(picture(12.4), &rough);
        for ([x, y], found) in starts.iter().zip(sharp) {
            let [there, down] = found.expect("the same detail is there").place;
            assert!((there - x - 12.4).abs() < 0.1 && (down - y).abs() < 0.1);
        }
    }

    #[test]
    fn a_place_that_looks_different_is_dropped() {
        let sharpener = Sharpener::new(picture(0.0), vec![[60.0, 60.0]]);
        let flat = Gray {
            values: vec![90.0; 160 * 120],
            ..picture(0.0)
        };
        assert_eq!(sharpener.sharpen(flat, &[Some([60.0, 60.0])]), [None]);
    }
}
