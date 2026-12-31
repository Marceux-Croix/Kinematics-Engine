//! Corrects the followed places with what is already known about the machine.
//!
//! What goes in: each place as the tracker found it, together with the picture around it, and
//! later an answer. What comes out: the places where the picture around each point is found again
//! with the turn and stretch that the answer gives, and how exact each of them is.
//!
//! The tracker must find place, turn and stretch in one picture. Near an edge these can stand
//! in for each other, and the error is similar in all pictures, so more pictures do not cancel
//! it. An answer knows the turn of each part to a few degrees, which is much better than what
//! one small patch shows. An error of the answer has little effect here: 5 degrees change the
//! stretch by a few hundredths, and the place by about a tenth of a pixel. The place itself still
//! comes from the picture alone. The answer only tells where to begin.

use crate::lane::View;
use estimator::{Fit, Observations, PatchShape, Track, expected_places, patch_shapes};
use std::{iter, ops::Range, thread};
use vision::{Drift, Gray, Piece, Seen, find_held, step_back, workers};

/// The blur of a place that is not found again, or that the tracker could not make sharp. Its
/// usual error is about 1.5 pixels.
const ROUGH: f64 = 4.0;

/// All places as they were found, and the answer that corrects them.
#[derive(Default)]
pub(crate) struct FirmPlaces {
    /// So many tracks came from an earlier run and stand before the others. Their pictures are
    /// gone, so their places stay as they are.
    earlier: usize,
    tracks: Vec<Followed>,
    answer: Option<Fit>,
    /// The poses before this one are already corrected with the present answer.
    corrected: usize,
    /// Whether the last correction used the answer.
    was_used: bool,
}

/// One track as it was found.
struct Followed {
    start: [f64; 2],
    first: Piece,
    found: Vec<Option<Found>>,
}

struct Found {
    place: [f64; 2],
    blur: f64,
    shape: Option<PatchShape>,
    /// The picture around the place, and how the whole picture had changed.
    piece: Piece,
    drift: Drift,
}

/// The place and the blur of a track in one pose.
type Place = ([f64; 2], f64);

impl FirmPlaces {
    /// For a run that adds its tracks to so many earlier ones.
    pub fn after(earlier: usize) -> Self {
        Self {
            earlier,
            ..Self::default()
        }
    }

    /// Begins the next track, at its place in the first picture.
    pub fn begin(&mut self, first: &Gray, start: [f64; 2]) {
        self.tracks.push(Followed {
            start,
            first: Piece::cut(first, start),
            found: vec![],
        });
    }

    /// Keeps a place as the tracker found it. `track` counts the earlier tracks too.
    pub fn note(&mut self, track: usize, pose: usize, seen: &Seen, view: View) {
        let own = &mut self.tracks[track - self.earlier].found;
        if own.len() <= pose {
            own.resize_with(pose + 1, || None);
        }
        own[pose] = Some(Found {
            place: seen.place,
            blur: seen.blur,
            shape: seen.shape,
            piece: view.piece,
            drift: view.drift,
        });
    }

    /// Takes a new answer. The next correction begins with the places as they were found, so an
    /// earlier answer leaves no trace.
    pub fn learn(&mut self, answer: Fit) {
        self.answer = Some(answer);
        self.corrected = 0;
    }

    /// Corrects the places in `seen` with the answer. An answer that is not sure of the parts, or
    /// that does not explain the places as they were found, brings all places back. The motion
    /// of a wrong part would pull them to itself, and the wrong answer would then look right.
    ///
    /// Only the poses before `end` are corrected. The places of later poses must not be noted yet.
    pub fn correct(&mut self, seen: &mut Observations, end: usize) {
        let Some(answer) = &self.answer else { return };
        let expected = expected_places(answer, seen).split_off(self.earlier);
        let is_used = answer.is_sure_of_parts()
            && self
                .usual_miss(&expected, seen)
                .is_some_and(|miss| answer.explains(miss));
        let begin = match is_used == self.was_used {
            true => self.corrected,
            false => 0,
        };
        let poses = begin..end;
        let places = match is_used {
            true => self.search(answer, &expected, seen, &poses),
            false => self.tracks.iter().map(|own| own.found_in(&poses)).collect(),
        };
        for (track, places) in seen.tracks[self.earlier..].iter_mut().zip(places) {
            for (pose, place) in poses.clone().zip(places) {
                // A place that is gone from `seen` was dropped after a bump.
                if let (Some((place, blur)), Some(pixel)) = (place, &mut track.pixels[pose]) {
                    (*pixel, track.blur[pose]) = (place, blur);
                }
            }
        }
        self.corrected = poses.end;
        self.was_used = is_used;
    }

    /// The middle distance between the places as they were found and the expected ones, one list
    /// for each track of this run. As in
    /// the calculation, it is divided by the blur. Places that are gone from `seen` do not count.
    fn usual_miss(&self, expected: &[Vec<Option<[f64; 2]>>], seen: &Observations) -> Option<f64> {
        let tracks = self
            .tracks
            .iter()
            .zip(expected)
            .zip(&seen.tracks[self.earlier..]);
        let of_track = |((own, expected), track): ((&Followed, &Vec<_>), &Track)| {
            let places = own.found.iter().zip(expected).zip(&track.pixels);
            let miss = |((found, expected), pixel): ((&Option<Found>, &Option<[f64; 2]>), &_)| {
                let (found, [x, y], Some(_)) = (found.as_ref()?, (*expected)?, pixel) else {
                    return None;
                };
                Some((found.place[0] - x).hypot(found.place[1] - y) / found.blur)
            };
            places.filter_map(miss).collect::<Vec<f64>>()
        };
        let mut misses: Vec<f64> = tracks.flat_map(of_track).collect();
        misses.sort_by(f64::total_cmp);
        misses.get(misses.len() / 2).copied()
    }

    /// Looks for each track again in these poses.
    fn search(
        &self,
        answer: &Fit,
        expected: &[Vec<Option<[f64; 2]>>],
        seen: &Observations,
        poses: &Range<usize>,
    ) -> Vec<Vec<Option<Place>>> {
        let own = self.tracks.iter();
        let own = own.map(|own| own.found.iter().map(|at| at.as_ref()?.shape).collect());
        let measured: Vec<Vec<Option<PatchShape>>> =
            iter::repeat_n(vec![], self.earlier).chain(own).collect();
        let shapes = patch_shapes(answer, seen, &measured).split_off(self.earlier);
        let all: Vec<_> = self.tracks.iter().zip(&shapes).zip(expected).collect();
        let share = all.len().div_ceil(workers()).max(1);
        thread::scope(|scope| {
            let parts = all.chunks(share).map(|part| {
                scope.spawn(move || {
                    step_back();
                    let search = |((own, shapes), expected): &((&Followed, &Vec<_>), &Vec<_>)| {
                        own.search(shapes, expected, poses)
                    };
                    part.iter().map(search).collect::<Vec<_>>()
                })
            });
            let parts: Vec<_> = parts.collect();
            let done = parts.into_iter().map(|part| part.join());
            done.flat_map(|part| part.expect("plain arithmetic"))
                .collect()
        })
    }
}

impl Followed {
    /// The places as the tracker found them, one for each pose.
    fn found_in(&self, poses: &Range<usize>) -> Vec<Option<Place>> {
        let found = |pose: usize| {
            let found = self.found.get(pose)?.as_ref()?;
            Some((found.place, found.blur))
        };
        poses.clone().map(found).collect()
    }

    /// The places with the shapes and near the places that an answer gives, one for each pose.
    /// `shapes` and `expected` may be shorter than the poses.
    fn search(
        &self,
        shapes: &[Option<PatchShape>],
        expected: &[Option<[f64; 2]>],
        poses: &Range<usize>,
    ) -> Vec<Option<Place>> {
        // Without clear detail, the search would find the nearest edge.
        let mut found = self.found.iter().flatten();
        let is_clear = found.any(|found| found.shape.is_some());
        let search = |pose: usize| {
            let found = self.found.get(pose)?.as_ref()?;
            let again = || {
                let there = found.drift.apply((*expected.get(pose)?)?);
                let shape = shapes.get(pose)?.as_ref()?;
                let held = find_held(&self.first, self.start, &found.piece, there, shape)?;
                Some((found.drift.undo(held.place), held.blur))
            };
            let is_rough = is_clear || found.blur > 1.0;
            let blur = if is_rough { ROUGH } else { found.blur };
            let again = is_clear.then(again).flatten();
            Some(again.unwrap_or((found.place, blur)))
        };
        poses.clone().map(search).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const START: [f64; 2] = [40.5, 40.5];
    const FOUND: [f64; 2] = [44.5, 40.5];
    const LEVEL: Option<PatchShape> = Some([1.0, 0.0, 0.0, 1.0]);

    /// Brightness that changes both ways, moved to the right by `shift`.
    fn picture(shift: f32) -> Gray {
        let value = |x: f32, y: f32| {
            let x = x - shift;
            128.0 + 50.0 * (0.31 * x + 0.12 * y).sin() + 50.0 * (0.23 * y - 0.27 * x).cos()
        };
        let places = (0..80).flat_map(|y| (0..80).map(move |x| (x as f32, y as f32)));
        Gray {
            width: 80,
            height: 80,
            values: places.map(|(x, y)| value(x, y)).collect(),
        }
    }

    /// One track whose place moves by 3 pixels in pose 1. The tracker found it 1 pixel away.
    fn noted(shape: Option<PatchShape>, blur: f64) -> FirmPlaces {
        let mut firm = FirmPlaces::default();
        firm.begin(&picture(0.0), START);
        let seen = Seen {
            place: FOUND,
            blur,
            shape,
        };
        let view = View {
            piece: Piece::cut(&picture(3.0), FOUND),
            drift: Drift::NONE,
        };
        firm.note(0, 1, &seen, view);
        firm
    }

    /// The place in pose 1 when an answer expects it there.
    fn search(firm: &FirmPlaces, expected: [f64; 2]) -> Place {
        let expected = [None, Some(expected)];
        firm.tracks[0].search(&[None, LEVEL], &expected, &(1..2))[0].unwrap()
    }

    #[test]
    fn a_place_is_found_again_wherever_the_answer_expects_it() {
        let firm = noted(LEVEL, 1.0);
        for expected in [[42.0, 41.5], [45.0, 40.0]] {
            let ([across, down], blur) = search(&firm, expected);
            assert!((across - 43.5).abs() < 0.05 && (down - 40.5).abs() < 0.05);
            assert!(blur < 1.0);
        }
        // The place as it was found is still there for the next answer.
        assert_eq!(firm.tracks[0].found_in(&(0..2)), [None, Some((FOUND, 1.0))]);
    }

    #[test]
    fn a_place_that_is_not_found_stays_and_counts_less() {
        let firm = noted(LEVEL, 1.0);
        assert_eq!(search(&firm, [70.0, 40.5]), (FOUND, ROUGH));
    }

    #[test]
    fn a_track_without_clear_detail_stays_where_it_was() {
        assert_eq!(search(&noted(None, 2.5), [43.0, 40.5]), (FOUND, ROUGH));
        // The simple tracker measures no shapes, and all its places are sharp.
        assert_eq!(search(&noted(None, 1.0), [43.0, 40.5]), (FOUND, 1.0));
    }

    #[test]
    fn the_places_as_they_were_found_judge_the_answer() {
        let firm = noted(LEVEL, 2.0);
        let mut seen = Observations {
            tracks: vec![Track::new(0, vec![Some(START), Some([43.5, 40.5])])],
            ..Observations::default()
        };
        let expected = [vec![Some(START), Some([47.5, 44.5])]];
        assert_eq!(firm.usual_miss(&expected, &seen), Some(2.5));
        seen.tracks[0].pixels[1] = None;
        assert_eq!(firm.usual_miss(&expected, &seen), None);
    }

    #[test]
    fn the_tracks_of_an_earlier_run_only_shift_the_numbers() {
        let mut firm = noted(LEVEL, 2.0);
        firm.earlier = 1;
        let old = Track::new(0, vec![Some(START), Some([90.0, 90.0])]);
        let own = Track::new(1, vec![Some(START), Some([43.5, 40.5])]);
        let seen = Observations {
            tracks: vec![old, own],
            ..Observations::default()
        };
        let expected = [vec![Some(START), Some([47.5, 44.5])]];
        assert_eq!(firm.usual_miss(&expected, &seen), Some(2.5));
        let view = View {
            piece: Piece::cut(&picture(3.0), FOUND),
            drift: Drift::NONE,
        };
        firm.note(1, 2, &Seen::sharp(FOUND), view);
        assert_eq!(firm.tracks[0].found_in(&(2..3)), [Some((FOUND, 1.0))]);
    }

    #[test]
    fn without_an_answer_nothing_changes() {
        let mut seen = Observations {
            motors: vec![vec![0.0], vec![0.1]],
            tracks: vec![Track::new(0, vec![Some(START), Some(FOUND)])],
            ..Observations::default()
        };
        noted(LEVEL, 1.0).correct(&mut seen, 2);
        assert_eq!(seen.tracks[0].pixels[1], Some(FOUND));
    }
}
