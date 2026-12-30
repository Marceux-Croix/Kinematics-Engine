//! Tells where an answer expects each followed point in each picture.

use crate::{
    Fit, Observations,
    residuals::{Motions, predicted},
};

/// The expected pixel for each track and pose, or `None` where the fit does not place the point.
/// The fit may be older than the observations: a track that it does not know has no places.
pub fn expected_places(fit: &Fit, seen: &Observations) -> Vec<Vec<Option<[f64; 2]>>> {
    // The fit counts joints, not motors.
    let seen = &fit.structure.as_joints(seen);
    let motions = Motions::new(fit, seen);
    let of_track = |track: usize| {
        let place = |pose: usize| predicted(fit, seen, &motions, track, pose).map(Into::into);
        let is_known = track < fit.points.len();
        let poses = 0..seen.motors.len();
        poses
            .map(|pose| is_known.then(|| place(pose)).flatten())
            .collect()
    };
    (0..seen.tracks.len()).map(of_track).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Structure, Track, init::blank_fit};
    use mechanism::JointKind;
    use nalgebra::Point3;

    #[test]
    fn a_point_is_expected_where_its_own_motor_takes_it() {
        // Another motor comes first. It moves nothing, so it has no joint.
        let structure = Structure {
            parent: vec![None],
            kinds: vec![JointKind::Rotating],
            drives: vec![vec![(1, 1.0)]],
            notes: vec![None; 2],
            link_of_track: vec![Some(0)],
        };
        let track = Track::new(0, vec![None; 3]);
        let quarter = std::f64::consts::FRAC_PI_2;
        let seen = Observations {
            picture_sizes: vec![[1000.0, 600.0]],
            motors: vec![vec![0.0, 0.0], vec![0.7, 0.0], vec![0.0, quarter]],
            // The second track is new to the fit.
            tracks: vec![track; 2],
        };
        let one = Observations {
            tracks: seen.tracks[..1].to_vec(),
            ..seen.clone()
        };
        // The axis goes through the middle of the picture, along the line of sight.
        let mut fit = blank_fit(&one, &structure, 1.0, false, 0.4);
        fit.points = vec![Some(Point3::new(0.1, 0.0, 1.0))];
        let places = expected_places(&fit, &seen);
        for (place, [x, y]) in
            places[0]
                .iter()
                .zip([[600.0, 300.0], [600.0, 300.0], [500.0, 400.0]])
        {
            let [across, down] = place.unwrap();
            assert!((across - x).hypot(down - y) < 1e-6);
        }
        assert_eq!(places[1], [None; 3]);
    }
}
