//! The tracker: rough places from the network, made sharp in the full picture.

use crate::{
    Model, ModelError,
    model::{Features, Found},
    shrink::{to_large, to_small},
};
use std::{
    iter,
    sync::{Arc, Mutex},
};
use vision::{Gray, Seen, Sharpener, Tracker, center, pick_plain_points, pick_points};

/// Pictures that the network looks at together. The first one is always among them.
const TOGETHER: usize = 8;
/// Most new pictures at once. A far move has up to 27, and all of them at once need several GB
/// of memory.
const AT_ONCE: usize = 8;
/// Pictures from before the new ones that the network sees again, so that it knows where the
/// points came from.
const BEFORE: usize = 4;
/// A point counts as seen from this score.
const SEEN: f32 = 0.5;
/// From this score a place counts even when it cannot be made sharp, for example because the
/// part has turned and looks different now.
const SURE: f32 = 0.9;
/// The usual error of such a place against a sharp one, about 1.6 to 0.6 pixels in the sets
/// of `docs/trials/tracker-comparison.md`.
const BLUR: f64 = 2.5;

/// Follows points of one camera with the neural network.
pub struct NeuralTracker {
    model: Arc<Model>,
    /// Why the network stopped working. After that no point is seen.
    fault: Arc<Mutex<Option<String>>>,
    start: Option<Start>,
    /// The latest pictures of this move, without the first one.
    since: Vec<Features>,
}

/// What is kept of the first picture.
struct Start {
    features: Features,
    /// The points in the small picture. The first ones have clear detail and can be made
    /// sharp. The others lie on plain places, where the nearest edge would mislead.
    points: Vec<[f32; 2]>,
    sharpener: Sharpener,
}

impl NeuralTracker {
    /// `fault` receives the first error of the network, for the caller to read.
    pub fn new(model: Arc<Model>, fault: Arc<Mutex<Option<String>>>) -> Self {
        Self {
            model,
            fault,
            start: None,
            since: vec![],
        }
    }

    /// Keeps the first error of the network in `fault`.
    fn note(&self, error: &ModelError) {
        let mut fault = self.fault.lock().expect("no panic while locked");
        fault.get_or_insert(error.to_string());
    }

    /// Where the points are in the last `new` pictures of `since`.
    fn find(&self, start: &Start, new: usize) -> Result<Vec<Vec<Found>>, ModelError> {
        let mut pictures = vec![&start.features];
        pictures.extend(&self.since);
        let found = self.model.find(&pictures, &start.points)?;
        let last = pictures.len() - new;
        Ok((last..pictures.len())
            .map(|picture| found.iter().map(|point| point[picture]).collect())
            .collect())
    }

    /// Prepares the first picture. The points have pixel centers at whole numbers.
    fn begin(
        &self,
        first: Gray,
        clear: Vec<[f32; 2]>,
        plain: Vec<[f32; 2]>,
    ) -> Result<Start, ModelError> {
        Ok(Start {
            features: self.model.features(std::slice::from_ref(&first))?.remove(0),
            points: clear
                .iter()
                .chain(&plain)
                .map(|&point| to_small(point, &first))
                .collect(),
            sharpener: Sharpener::new(first, clear),
        })
    }

    /// Where the places of the first picture are in a picture that was taken at any
    /// time later, for example after a long move.
    pub fn locate(&mut self, first: Gray, places: &[[f64; 2]], now: Gray) -> Vec<Option<Seen>> {
        let points = places
            .iter()
            .map(|place| place.map(|value| (value - 0.5) as f32))
            .collect();
        self.since.clear();
        match self.begin(first, points, vec![]) {
            Ok(start) => self.start = Some(start),
            Err(error) => {
                self.note(&error);
                return vec![None; places.len()];
            }
        }
        let found = self.go_on(vec![now]).pop().unwrap_or_default();
        let mut found = found.into_iter();
        places.iter().map(|_| found.next().flatten()).collect()
    }

    /// Adds these pictures to those of the move, drops the oldest, and finds the points in
    /// the new ones.
    fn try_follow(&mut self, pictures: &[Gray]) -> Result<Vec<Vec<Found>>, ModelError> {
        self.since.extend(self.model.features(pictures)?);
        let old = self.since.len().saturating_sub(kept(pictures.len()));
        self.since.drain(..old);
        match &self.start {
            Some(start) if !start.points.is_empty() => self.find(start, pictures.len()),
            _ => Ok(vec![vec![]; pictures.len()]),
        }
    }

    /// Follows the points in more pictures of the same move.
    fn go_on(&mut self, pictures: Vec<Gray>) -> Vec<Vec<Option<Seen>>> {
        let found = match self.try_follow(&pictures) {
            Ok(found) => found,
            Err(error) => {
                self.note(&error);
                vec![vec![]; pictures.len()]
            }
        };
        let Some(start) = &self.start else {
            return vec![vec![]; pictures.len()];
        };
        let sharpen = |(picture, found): (Gray, Vec<Found>)| {
            let size = [picture.width, picture.height];
            let above = |least: f32| {
                let mut places = vec![None; start.points.len()];
                for (place, found) in places.iter_mut().zip(&found) {
                    *place = (found.score > least).then(|| to_large(found.place, size));
                }
                places
            };
            let (rough, sure) = (above(SEEN), above(SURE));
            let sharp = start.sharpener.sharpen(picture, &rough);
            let best = sharp.into_iter().chain(iter::repeat(None)).zip(sure);
            best.map(|(sharp, sure)| {
                let sharp = sharp.map(|sharp| Seen {
                    shape: Some(sharp.shape.map(f64::from)),
                    ..Seen::sharp(center(sharp.place))
                });
                sharp.or(sure.map(|place| Seen {
                    place: center(place),
                    blur: BLUR,
                    shape: None,
                }))
            })
            .collect()
        };
        pictures.into_iter().zip(found).map(sharpen).collect()
    }
}

impl Tracker for NeuralTracker {
    fn start(&mut self, first: Gray, moving: &[Gray]) -> Vec<[f64; 2]> {
        let clear = pick_points(&first, moving);
        let plain = pick_plain_points(&first, moving, &clear);
        let places = clear.iter().chain(&plain);
        let places = places.map(|&point| center(point)).collect();
        self.since.clear();
        match self.begin(first, clear, plain) {
            Ok(start) => self.start = Some(start),
            Err(error) => {
                self.note(&error);
                return vec![];
            }
        }
        places
    }

    fn next(&mut self, picture: Gray) -> Vec<Option<Seen>> {
        self.go_on(vec![picture]).pop().unwrap_or_default()
    }

    fn restart(&mut self) {
        self.since.clear();
    }

    fn follow(&mut self, mut pictures: Vec<Gray>) -> Vec<Vec<Option<Seen>>> {
        self.restart();
        let mut places = Vec::with_capacity(pictures.len());
        while !pictures.is_empty() {
            let later = pictures.split_off(AT_ONCE.min(pictures.len()));
            places.extend(self.go_on(pictures));
            pictures = later;
        }
        places
    }
}

/// How many pictures of a move the network looks at when this many of them are new.
fn kept(new: usize) -> usize {
    (TOGETHER - 1).max(new + BEFORE)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_network_sees_some_pictures_from_before_but_never_a_whole_far_move() {
        assert_eq!(kept(1), TOGETHER - 1);
        assert_eq!(kept(5), 5 + BEFORE);
        assert_eq!(kept(AT_ONCE), 12);
    }
}
