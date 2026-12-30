//! Recordings in which some or all followed pixels are replaced by true ones.

use crate::sightings::Sighting;
use estimator::Observations;
use nalgebra::Vector2;
use rand::{RngExt, SeedableRng, rngs::StdRng, seq::SliceRandom};
use std::collections::HashMap;

/// Which followed pixels stay as they are.
#[derive(Clone, Copy, PartialEq)]
pub enum Mixture {
    /// All of them.
    Followed,
    /// None: true pixels with random errors, as many small and large ones as before.
    Random,
    /// None: true pixels without errors.
    Exact,
    /// Those that were made sharp. The rough ones get random errors.
    Sharp,
    /// The rough ones. Those that were made sharp get random errors.
    Rough,
    /// All, but without the usual error of each track.
    WithoutTrackBias,
    /// Only the usual error of each track, on true pixels.
    TrackBias,
    /// All but those whose spot was hidden.
    NotHidden,
}

impl Mixture {
    pub const ALL: [Self; 8] = [
        Self::Followed,
        Self::Random,
        Self::Exact,
        Self::Sharp,
        Self::Rough,
        Self::WithoutTrackBias,
        Self::TrackBias,
        Self::NotHidden,
    ];

    /// The word for this mixture in the variable `SOLVE` and in the output.
    pub fn name(self) -> &'static str {
        match self {
            Self::Followed => "followed",
            Self::Random => "random",
            Self::Exact => "exact",
            Self::Sharp => "sharp",
            Self::Rough => "rough",
            Self::WithoutTrackBias => "no-track-bias",
            Self::TrackBias => "track-bias",
            Self::NotHidden => "not-hidden",
        }
    }

    /// The recording with the replaced pixels.
    pub fn apply(self, seen: &Observations, sightings: &[Sighting]) -> Observations {
        let mut mixed = seen.clone();
        let random = shuffled_errors(sightings);
        let bias = track_bias(sightings);
        for (one, random) in sightings.iter().zip(random) {
            let sharp = one.blur <= 1.0;
            let error = match self {
                Self::Followed => Some(one.error),
                Self::Random => Some(random),
                Self::Exact => Some(Vector2::zeros()),
                Self::Sharp => Some(if sharp { one.error } else { random }),
                Self::Rough => Some(if sharp { random } else { one.error }),
                Self::WithoutTrackBias => Some(one.error - bias[&one.track]),
                Self::TrackBias => Some(bias[&one.track]),
                Self::NotHidden => (!one.hidden).then_some(one.error),
            };
            mixed.tracks[one.track].pixels[one.pose] =
                error.map(|error| (one.truth + error).into());
        }
        mixed
    }
}

/// Errors of the same sizes as the followed ones, dealt out by chance and turned to random
/// sides. Sharp and rough pixels keep their own sizes.
fn shuffled_errors(sightings: &[Sighting]) -> Vec<Vector2<f64>> {
    let mut rng = StdRng::seed_from_u64(1);
    let mut errors = vec![Vector2::zeros(); sightings.len()];
    for sharp in [true, false] {
        let own: Vec<usize> = (0..sightings.len())
            .filter(|&i| (sightings[i].blur <= 1.0) == sharp)
            .collect();
        let mut sizes: Vec<f64> = own.iter().map(|&i| sightings[i].error.norm()).collect();
        sizes.shuffle(&mut rng);
        for (index, size) in own.into_iter().zip(sizes) {
            let angle: f64 = rng.random_range(0.0..std::f64::consts::TAU);
            errors[index] = Vector2::new(angle.cos(), angle.sin()) * size;
        }
    }
    errors
}

/// The middle error of each track, for each side of the picture.
fn track_bias(sightings: &[Sighting]) -> HashMap<usize, Vector2<f64>> {
    let mut of_track: HashMap<usize, Vec<Vector2<f64>>> = HashMap::new();
    for one in sightings {
        of_track.entry(one.track).or_default().push(one.error);
    }
    let middle = |errors: Vec<Vector2<f64>>| {
        let along = |axis: usize| {
            let mut values: Vec<f64> = errors.iter().map(|error| error[axis]).collect();
            values.sort_by(f64::total_cmp);
            values[values.len() / 2]
        };
        Vector2::new(along(0), along(1))
    };
    let tracks = of_track.into_iter();
    tracks
        .map(|(track, errors)| (track, middle(errors)))
        .collect()
}
