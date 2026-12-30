//! Tells whether the pictures show on which part a point is.
//!
//! A point goes to the part nearest to the base that explains it. While only the first joint
//! turns, a point of any later part moves like a point of the first part. So a point that was
//! never seen while the next joint was turned can be on any part from here on. For the
//! calculation of the joints this does no harm, because each choice explains the pictures. But
//! the shape of the part would become far too large.

use crate::{Fit, Observations};

/// The next joint must be turned this far (radians, or units of length for a slide) to count.
const TURNED: f64 = 0.1;
/// The point must be seen in at least this many such pictures.
const FEWEST: usize = 3;

/// Returns whether `track` was seen often enough while each joint that its part carries was
/// turned. `seen` has one column of movements for each joint.
pub(crate) fn is_decided(fit: &Fit, seen: &Observations, track: usize) -> bool {
    let Some(link) = fit.structure.link_of_track[track] else {
        return false;
    };
    let pixels = &seen.tracks[track].pixels;
    let carried = (0..fit.structure.parent.len());
    let mut carried = carried.filter(|&joint| fit.structure.parent[joint] == Some(link));
    carried.all(|joint| {
        // A passive joint follows the others, so its own movement is not in the data.
        fit.is_passive(joint) || {
            let turned = |pose: &usize| {
                (fit.ratios[joint] * seen.moved(*pose, joint)).abs() > TURNED
                    && pixels[*pose].is_some()
            };
            (0..pixels.len()).filter(turned).count() >= FEWEST
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Track, test_arm::arm};

    #[test]
    fn a_point_must_be_seen_while_the_next_joint_is_turned() {
        let mut fit = arm();
        // Four pictures with joint 1 turned alone, then four with joint 2 turned.
        let turned = |pose: usize| match pose {
            0 => vec![0.0; 5],
            1..=4 => vec![0.4, 0.0, 0.0, 0.0, 0.0],
            _ => vec![0.0, 0.4, 0.0, 0.0, 0.0],
        };
        let place = Some([600.0, 300.0]);
        let short = (0..9).map(|pose| place.filter(|_| pose < 5)).collect();
        let seen = Observations {
            picture_sizes: vec![[1280.0, 720.0]],
            motors: (0..9).map(turned).collect(),
            tracks: vec![Track::new(0, short), Track::new(0, vec![place; 9])],
        };
        fit.structure.link_of_track = vec![Some(0); 2];
        assert!(!is_decided(&fit, &seen, 0));
        assert!(is_decided(&fit, &seen, 1));
        // The last part carries nothing, so a point that moves with it is on it.
        fit.structure.link_of_track = vec![Some(4); 2];
        assert!(is_decided(&fit, &seen, 0));
    }
}
