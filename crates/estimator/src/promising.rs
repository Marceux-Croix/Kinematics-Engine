//! Whether a first solution can be near the right answer.
//!
//! What goes in: its error in the pictures. What comes out: whether this error is small enough. A
//! first solution has no check of the order of its joints yet, so its error can be large although it
//! leads to the right answer. But when it is small, no other start is needed.

use crate::Observations;

/// The error for each sighting, as a square, is at most this many times the square of the usual
/// tracking error. In the recordings of a robot hand, right first solutions had 1.05 to 1.25 and wrong
/// ones 1.75 to 4.5.
const PROMISING: f64 = 1.6;

/// Whether a solution with this whole error (`fair_cost`) is promising. `noise` is the usual tracking
/// error in pixels.
pub(crate) fn is_promising(cost: f64, seen: &Observations, noise: f64) -> bool {
    let sightings = seen
        .tracks
        .iter()
        .map(|track| track.pixels.iter().flatten().count());
    cost <= PROMISING * noise * noise * sightings.sum::<usize>() as f64
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Track;

    #[test]
    fn the_limit_is_for_each_sighting() {
        let pixels = vec![Some([1.0, 2.0]), None, Some([1.0, 3.0])];
        let seen = Observations {
            picture_sizes: vec![[1280.0, 720.0]],
            motors: vec![vec![0.0]; 3],
            tracks: vec![Track::new(0, pixels); 5],
        };
        // Ten sightings, each with an error of half a pixel.
        assert!(is_promising(10.0 * 0.25 * 1.5, &seen, 0.5));
        assert!(!is_promising(10.0 * 0.25 * 1.7, &seen, 0.5));
        assert!(!is_promising(f64::INFINITY, &seen, 0.5));
    }
}
