//! Corrects the followed places with what is already known about the machine.
//!
//! What goes in: each place as the tracker found it, together with the turn and stretch of the
//! picture around it, and later an answer. What comes out: the places that the tracker would have
//! found with the turn and stretch that the answer gives.
//!
//! The tracker must find place, turn and stretch in one picture. Near an edge these can stand
//! in for each other, and the error is similar in all pictures, so more pictures do not cancel
//! it. An answer knows the turn of each part to a few degrees, which is much better than what
//! one small patch shows. An error of the answer has little effect here: 5 degrees change the
//! stretch by a few hundredths, and the place by about a tenth of a pixel.

use estimator::{Fit, Observations, PatchShape, patch_shapes};
use vision::{FreeShape, Seen};

/// A place that must move farther than this, in pixels, is not exact.
const FARTHEST: f64 = 3.0;
/// The blur of such a place, as for the places that the tracker could not make sharp.
const BLUR: f64 = 2.5;

/// The places as they were found, for each track and pose. Only places with a shape are kept.
#[derive(Default)]
pub(crate) struct FirmPlaces {
    found: Vec<Vec<Option<Found>>>,
}

#[derive(Clone, Copy)]
struct Found {
    place: [f64; 2],
    blur: f64,
    shape: FreeShape,
}

impl FirmPlaces {
    /// Keeps a place as the tracker found it.
    pub fn note(&mut self, track: usize, pose: usize, seen: &Seen) {
        let Some(shape) = seen.shape else { return };
        if self.found.len() <= track {
            self.found.resize(track + 1, vec![]);
        }
        let own = &mut self.found[track];
        if own.len() <= pose {
            own.resize(pose + 1, None);
        }
        own[pose] = Some(Found {
            place: seen.place,
            blur: seen.blur,
            shape,
        });
    }

    /// Corrects the places in `seen` with an answer. Each call begins with the places as they
    /// were found, so an earlier answer leaves no trace. An answer that is not sure of the parts
    /// brings all places back.
    pub fn correct(&self, fit: &Fit, seen: &mut Observations) {
        let shape = |found: &Option<Found>| found.as_ref().map(|found| found.shape.shape);
        let measured: Vec<Vec<_>> = self
            .found
            .iter()
            .map(|own| own.iter().map(shape).collect())
            .collect();
        let shapes = match fit.is_sure_of_parts() {
            true => patch_shapes(fit, seen, &measured),
            // The motion of a wrong part would pull the places to itself.
            false => measured,
        };
        self.hold(&shapes, seen);
    }

    /// Moves each place to where it is when its patch has the shape that is given.
    fn hold(&self, shapes: &[Vec<Option<PatchShape>>], seen: &mut Observations) {
        for ((track, found), shapes) in seen.tracks.iter_mut().zip(&self.found).zip(shapes) {
            for (pose, (found, shape)) in found.iter().zip(shapes).enumerate() {
                // A place that is gone from `seen` was dropped after a bump.
                let (Some(found), Some(pixel)) = (found, &mut track.pixels[pose]) else {
                    continue;
                };
                (*pixel, track.blur[pose]) = match shape {
                    Some(shape) => found.with(shape),
                    None => (found.place, found.blur),
                };
            }
        }
    }
}

impl Found {
    /// The place and its blur when the patch has this shape.
    fn with(&self, shape: &PatchShape) -> ([f64; 2], f64) {
        let [across, down] = self.shape.shift_to(shape);
        if across.hypot(down) > FARTHEST {
            return (self.place, self.blur.max(BLUR));
        }
        ([self.place[0] + across, self.place[1] + down], self.blur)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use estimator::Track;
    use vision::{Gray, Sharpener};

    /// A place that the sharpener found on a bright corner, 3 pixels beside its tip.
    fn beside_a_corner() -> Seen {
        let soft = |distance: f32| 1.0 / (1.0 + (-1.5 * distance).exp());
        let value =
            |x: usize, y: usize| 60.0 + 120.0 * soft(x as f32 - 40.0) * soft(y as f32 - 40.0);
        let places = (0..80).flat_map(|y| (0..80).map(move |x| (x, y)));
        let picture = Gray {
            width: 80,
            height: 80,
            values: places.map(|(x, y)| value(x, y)).collect(),
        };
        let sharpener = Sharpener::new(picture.clone(), vec![[37.0, 37.0]]);
        let sharp = sharpener.sharpen(picture, &[Some([37.0, 37.0])])[0].unwrap();
        Seen {
            shape: sharp.shape,
            ..Seen::sharp([37.5, 37.5])
        }
    }

    /// Notes one place in pose 1 of a track with three poses.
    fn noted() -> (FirmPlaces, Observations) {
        let found = beside_a_corner();
        let mut track = Track::new(0, vec![None, Some(found.place), None]);
        track.blur = vec![1.0; 3];
        let mut firm = FirmPlaces::default();
        firm.note(0, 1, &found);
        let seen = Observations {
            tracks: vec![track],
            ..Observations::default()
        };
        (firm, seen)
    }

    #[test]
    fn a_place_moves_with_the_shape_and_comes_back() {
        let (firm, mut seen) = noted();
        let larger = Some([1.06, 0.0, 0.0, 1.06]);
        // Twice, because the second call must begin with the place as it was found.
        for _ in 0..2 {
            firm.hold(&[vec![None, larger]], &mut seen);
            let [across, down] = seen.tracks[0].pixels[1].unwrap();
            assert!((across - 37.32).abs() < 0.05 && (down - 37.32).abs() < 0.05);
            assert_eq!(seen.tracks[0].blur[1], 1.0);
        }
        firm.hold(&[vec![None, None]], &mut seen);
        assert_eq!(seen.tracks[0].pixels[1], Some([37.5; 2]));
    }

    #[test]
    fn a_place_that_would_move_far_stays_and_counts_less() {
        let (firm, mut seen) = noted();
        firm.hold(&[vec![None, Some([4.0, 0.0, 0.0, 4.0])]], &mut seen);
        assert_eq!(seen.tracks[0].pixels[1], Some([37.5; 2]));
        assert_eq!(seen.tracks[0].blur[1], BLUR);
    }

    #[test]
    fn a_place_that_was_dropped_stays_away() {
        let (firm, mut seen) = noted();
        seen.tracks[0].pixels[1] = None;
        firm.hold(&[vec![None, Some([1.0, 0.0, 0.0, 1.0])]], &mut seen);
        assert_eq!(seen.tracks[0].pixels[1], None);
    }
}
