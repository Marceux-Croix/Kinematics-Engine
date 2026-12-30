//! Finds a branch of the machine on which two cameras contradict each other.
//!
//! Each camera can take a branch (for example a finger) for its mirror image. When the answers
//! of two cameras are joined, the points of one of them then fit nowhere and are dropped. The
//! points that remain fit well, but the branch can still be the wrong image. So the dropped
//! points are the sign to look for.

use crate::{Fit, Observations};

/// Fewer points of one camera on a branch than this can all have slipped.
const FEWEST: usize = 4;

/// Returns whether two cameras contradict each other on the branch of the joint `base`, or on
/// one link of it. This is so when most points of one camera there were dropped, although
/// another camera sees that part well and the same camera sees the other branches well.
pub(crate) fn cameras_disagree(fit: &Fit, seen: &Observations, base: usize) -> bool {
    let is_near = |link: usize| fit.structure.chain(link)[0] == base;
    let cameras = 0..seen.picture_sizes.len();
    let is_split = |is_part: &dyn Fn(usize) -> bool| {
        let counts: Vec<_> = cameras
            .clone()
            .map(|c| count(fit, seen, c, is_part))
            .collect();
        let lost = |&camera: &usize| {
            let [all, used] = counts[camera];
            all >= FEWEST && 2 * used < all
        };
        counts.iter().any(|&counts| mostly(counts))
            && cameras
                .clone()
                .filter(lost)
                .any(|camera| mostly(count(fit, seen, camera, &|link| !is_near(link))))
    };
    let mut links = (0..fit.screws.len()).filter(|&link| is_near(link));
    is_split(&is_near) || links.any(|link| is_split(&|other| other == link))
}

/// Returns whether the fit uses less than half of all points of some camera. This is the check
/// for a closed ring: it holds its parts together, so one part cannot be a mirror image alone.
pub(crate) fn most_points_lost(fit: &Fit, seen: &Observations) -> bool {
    (0..seen.picture_sizes.len()).any(|camera| {
        let [all, used] = count(fit, seen, camera, &|_| true);
        all >= FEWEST && 2 * used < all
    })
}

/// Returns how many points a camera has on a part of the machine, and how many of them the fit
/// uses. `is_part` tells which links belong to the part.
fn count(
    fit: &Fit,
    seen: &Observations,
    camera: usize,
    is_part: &dyn Fn(usize) -> bool,
) -> [usize; 2] {
    let own = (0..seen.tracks.len()).filter(|&track| {
        let is_seen = seen.tracks[track].camera == camera && seen.tracks[track].pixels[0].is_some();
        is_seen && fit.structure.link_of_track[track].is_some_and(is_part)
    });
    own.fold([0, 0], |[all, used], track| {
        [all + 1, used + usize::from(fit.uses(track))]
    })
}

/// Returns whether a camera has enough points on a part and the fit uses at least half of them.
fn mostly([all, used]: [usize; 2]) -> bool {
    all >= FEWEST && 2 * used >= all
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Structure, Track, init::blank_fit};
    use mechanism::JointKind;
    use nalgebra::Point3;

    /// Two branches of two joints. Two cameras see five points on each link.
    fn hand() -> (Fit, Observations) {
        let tracks = (0..40).map(|t| Track::new(t / 20, vec![Some([600.0, 300.0]); 2]));
        let seen = Observations {
            picture_sizes: vec![[1280.0, 720.0]; 2],
            motors: vec![vec![0.0; 4]; 2],
            tracks: tracks.collect(),
        };
        let structure = Structure {
            parent: vec![None, Some(0), None, Some(2)],
            link_of_track: (0..40).map(|track| Some(track % 4)).collect(),
            kinds: vec![JointKind::Rotating; 4],
            drives: (0..4).map(|motor| vec![(motor, 1.0)]).collect(),
            notes: vec![None; 4],
        };
        let mut fit = blank_fit(&seen, &structure, 0.95, false, 0.4);
        fit.points.fill(Some(Point3::new(0.0, 0.0, 1.0)));
        (fit, seen)
    }

    /// Drops the points of a camera on the given links.
    fn drop(fit: &mut Fit, camera: usize, links: &[usize]) {
        let of_camera = fit.points[20 * camera..20 * (camera + 1)].iter_mut();
        // Twenty points for each camera, on four links in turn.
        for (_, point) in of_camera
            .enumerate()
            .filter(|(track, _)| links.contains(&(track % 4)))
        {
            *point = None;
        }
    }

    #[test]
    fn a_branch_that_one_camera_lost_is_split() {
        let (mut fit, seen) = hand();
        assert!(!cameras_disagree(&fit, &seen, 0));
        drop(&mut fit, 1, &[0, 1]);
        assert!(cameras_disagree(&fit, &seen, 0));
        assert!(!cameras_disagree(&fit, &seen, 2));
    }

    #[test]
    fn one_link_that_a_camera_lost_is_enough() {
        let (mut fit, seen) = hand();
        drop(&mut fit, 1, &[3]);
        assert!(cameras_disagree(&fit, &seen, 2));
        assert!(!cameras_disagree(&fit, &seen, 0));
    }

    #[test]
    fn a_camera_that_fits_nowhere_says_nothing_about_one_branch() {
        let (mut fit, seen) = hand();
        drop(&mut fit, 1, &[0, 1, 2, 3]);
        assert!(!cameras_disagree(&fit, &seen, 0));
    }
}
