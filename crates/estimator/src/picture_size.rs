//! Tells whether a joint moves its points far enough in the picture to show its axis.
//!
//! What goes in: a finished answer and the observations. What comes out: for each joint, whether
//! its points lie too near its axis. On a plain surface all points of a part can slip together by
//! a pixel, and then every part of the data gives the same wrong axis. The agreement check cannot
//! see that, but the size of the part in the picture tells how much such a slip matters.

use crate::{Fit, Observations, model::DISAGREE};
use nalgebra::Point3;

/// A slip in pixels that all points of a plain part can have in common.
const SLIP: f64 = 1.0;

/// Whether more than the points of its own part tell where the axis of a joint is, or the joint
/// has no axis to turn about.
pub(crate) fn is_held(fit: &Fit, joint: usize) -> bool {
    !fit.pins.is_empty()
        || fit.is_passive(joint)
        || fit.screws[joint].slides()
        || fit.parallel.iter().flatten().any(|&other| other == joint)
}

/// Returns, for each joint, whether a common slip of its points turns its axis by more than parts
/// of the data may disagree. Only a joint that turns freely counts. A closed ring and gears hold
/// the axes of their joints in other ways, and a sliding joint has no distance from its axis.
pub(crate) fn too_small(fit: &Fit, seen: &Observations) -> Vec<bool> {
    (0..fit.screws.len())
        .map(|joint| !is_held(fit, joint) && SLIP / pixels_per_radian(fit, seen, joint) > DISAGREE)
        .collect()
}

/// Returns how far a turn by one radian moves the usual (middle) point that the joint carries, in
/// pixels of the camera that shows it largest.
fn pixels_per_radian(fit: &Fit, seen: &Observations, joint: usize) -> f64 {
    let axis = &fit.screws[joint];
    let carried = |track: usize| -> Option<Point3<f64>> {
        let link = fit.structure.link_of_track[track].filter(|_| fit.uses(track))?;
        let is_carried = fit.structure.chain(link).contains(&joint);
        fit.points[track].filter(|_| is_carried)
    };
    let in_camera = |camera: usize| {
        let own = (0..seen.tracks.len()).filter(|&track| seen.tracks[track].camera == camera);
        let mut moves: Vec<f64> = own
            .filter_map(carried)
            .map(|point| {
                let away = axis.direction.cross(&(point - axis.through)).norm();
                let depth = (fit.to_camera[camera] * point).z.max(f64::MIN_POSITIVE);
                away * fit.lenses[camera].focal / depth
            })
            .collect();
        moves.sort_by(f64::total_cmp);
        moves.get(moves.len() / 2).copied().unwrap_or(0.0)
    };
    (0..fit.lenses.len()).map(in_camera).fold(0.0, f64::max)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Structure, Track, init::blank_fit};
    use mechanism::JointKind;
    use nalgebra::Vector3;

    /// One joint about the viewing direction, with points `away` pixels from its axis.
    fn turning(away: f64) -> (Fit, Observations) {
        let structure = Structure {
            parent: vec![None],
            kinds: vec![JointKind::Rotating],
            drives: vec![vec![(0, 1.0)]],
            notes: vec![None],
            link_of_track: vec![Some(0); 5],
        };
        let seen = Observations {
            picture_sizes: vec![[1280.0, 720.0]],
            motors: vec![vec![0.0], vec![0.1], vec![-0.1]],
            tracks: vec![Track::new(0, vec![Some([640.0 + away, 360.0]); 3]); 5],
        };
        let mut fit = blank_fit(&seen, &structure, 1.0, false, 0.4);
        fit.screws[0].direction = Vector3::z_axis();
        fit.screws[0].through = Point3::new(0.0, 0.0, 2.0);
        let place = Point3::new(2.0 * away / fit.lenses[0].focal, 0.0, 2.0);
        fit.points = vec![Some(place); 5];
        (fit, seen)
    }

    #[test]
    fn a_part_of_a_few_pixels_does_not_show_its_axis() {
        let (fit, seen) = turning(17.5);
        assert!((pixels_per_radian(&fit, &seen, 0) - 17.5).abs() < 1e-9);
        assert_eq!(too_small(&fit, &seen), [true]);
    }

    #[test]
    fn a_larger_part_shows_its_axis() {
        let (fit, seen) = turning(24.0);
        assert_eq!(too_small(&fit, &seen), [false]);
    }

    #[test]
    fn a_joint_that_slides_has_no_distance_from_its_axis() {
        let (mut fit, seen) = turning(5.0);
        fit.screws[0].kind = JointKind::Sliding;
        assert_eq!(too_small(&fit, &seen), [false]);
    }

    #[test]
    fn the_camera_that_shows_the_part_largest_counts() {
        let (mut fit, mut seen) = turning(10.0);
        seen.picture_sizes.push([1280.0, 720.0]);
        seen.tracks.extend(vec![
            Track {
                camera: 1,
                ..seen.tracks[0].clone()
            };
            5
        ]);
        fit.points.extend(fit.points.clone());
        fit.structure.link_of_track.extend(vec![Some(0); 5]);
        fit.lenses.push(fit.lenses[0]);
        let mut near = fit.to_camera[0];
        near.translation.vector.z -= 1.2;
        fit.to_camera.push(near);
        assert_eq!(too_small(&fit, &seen), [false]);
    }
}
