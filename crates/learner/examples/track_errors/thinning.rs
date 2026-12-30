//! Recordings with fewer of the points that lie on plain places.

use crate::sightings::Sighting;
use estimator::Observations;
use std::collections::{HashMap, HashSet};

/// Which followed pixels are left out.
#[derive(Clone, Copy, PartialEq)]
pub enum Thinning {
    /// All rough places, also those of clear tracks.
    NoRough,
    /// All plain tracks.
    NoPlain,
    /// Plain tracks that their link does not need to have so many tracks in all.
    Fill(usize),
}

impl Thinning {
    /// Each way, with its word for the variable `SOLVE` and the output.
    pub const ALL: [(&'static str, Self); 6] = [
        ("no-rough", Self::NoRough),
        ("no-plain", Self::NoPlain),
        ("fill-12", Self::Fill(12)),
        ("fill-20", Self::Fill(20)),
        ("fill-30", Self::Fill(30)),
        ("fill-45", Self::Fill(45)),
    ];

    /// The recording without the pixels that are left out.
    pub fn apply(self, seen: &Observations, sightings: &[Sighting]) -> Observations {
        let clear = clear_tracks(sightings);
        let place_in_link = places_in_link(sightings, &clear);
        let mut thinned = seen.clone();
        for one in sightings {
            let plain = !clear.contains(&one.track);
            let gone = match self {
                Self::NoRough => one.blur > 1.0,
                Self::NoPlain => plain,
                Self::Fill(most) => plain && place_in_link[&one.track] > most,
            };
            if gone {
                thinned.tracks[one.track].pixels[one.pose] = None;
            }
        }
        thinned
    }
}

/// The tracks with clear detail: they have a sharp place in at least a fifth of their
/// pictures. All others are plain tracks.
pub fn clear_tracks(sightings: &[Sighting]) -> HashSet<usize> {
    let is_clear = |own: &&[Sighting]| {
        let sharp = own.iter().filter(|one| one.blur <= 1.0).count();
        5 * sharp >= own.len()
    };
    let tracks = sightings.chunk_by(|a, b| a.track == b.track);
    tracks.filter(is_clear).map(|own| own[0].track).collect()
}

/// For each track, how many tracks its link has when the tracks are added one after the
/// other: first the clear ones, then the plain ones from all over the link.
fn places_in_link(sightings: &[Sighting], clear: &HashSet<usize>) -> HashMap<usize, usize> {
    let tracks = sightings.chunk_by(|a, b| a.track == b.track);
    let mut tracks: Vec<(usize, usize)> = tracks.map(|own| (own[0].track, own[0].link)).collect();
    // A fixed shuffle, because neighbors in the list are neighbors on the link.
    let shuffled = |track: usize| track.wrapping_mul(0x9E37_79B9) % 1009;
    tracks.sort_by_key(|(track, _)| (!clear.contains(track), shuffled(*track)));
    let mut count: HashMap<usize, usize> = HashMap::new();
    let place = |(track, link): (usize, usize)| {
        let own = count.entry(link).or_default();
        *own += 1;
        (track, *own)
    };
    tracks.into_iter().map(place).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use estimator::Track;
    use nalgebra::Vector2;

    #[test]
    fn a_link_keeps_its_clear_tracks_and_fills_up_with_plain_ones() {
        let blurs = [1.0, 2.5, 2.5, 2.5];
        let sighting = |(track, blur): (usize, &f64)| Sighting {
            track,
            pose: 1,
            link: 1,
            blur: *blur,
            truth: Vector2::zeros(),
            error: Vector2::zeros(),
            moved: Vector2::zeros(),
            slant: [0.0; 2],
            turned: 0.0,
            edge: 0.0,
            hidden: false,
        };
        let sightings: Vec<_> = blurs.iter().enumerate().map(sighting).collect();
        let seen = Observations {
            tracks: vec![Track::new(0, vec![Some([5.0, 5.0]); 2]); blurs.len()],
            ..Observations::default()
        };
        let left = |way: Thinning| {
            let thinned = way.apply(&seen, &sightings);
            let kept = thinned.tracks.iter().map(|t| t.pixels[1].is_some());
            kept.collect::<Vec<_>>()
        };
        assert_eq!(left(Thinning::NoPlain), [true, false, false, false]);
        let filled = left(Thinning::Fill(3));
        assert!(filled[0]);
        assert_eq!(filled.iter().filter(|kept| **kept).count(), 3);
    }
}
