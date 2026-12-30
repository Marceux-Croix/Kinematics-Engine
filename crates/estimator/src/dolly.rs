//! Makes the same machine farther away behind a longer lens, or nearer behind a wider one.
//!
//! The two look nearly alike when the machine turns little. A solution can stay at the wrong
//! distance, so other modules start it again from the distances that this one makes. In film, a
//! camera move with such a change of the lens is called a dolly zoom.

use crate::{Fit, init::mean_depth};
use nalgebra::{Translation3, Vector3};

/// Moves the whole machine along the line of view of the first camera, so that its mean
/// distance is `factor` times as large, and makes the lens of that camera longer by the same
/// factor. Points at the mean distance keep their pixels, and the others nearly do. The machine
/// keeps its size and shape. The other cameras see it as before.
pub(crate) fn dolly(fit: &Fit, factor: f64) -> Fit {
    let shift = Vector3::z() * mean_depth(fit) * (factor - 1.0);
    let mut fit = Fit {
        covariance: None,
        ..fit.clone()
    };
    fit.lenses[0].focal *= factor;
    for point in fit.points.iter_mut().flatten() {
        *point += shift;
    }
    for screw in &mut fit.screws {
        screw.through += shift;
    }
    for pin in &mut fit.pins {
        pin.axis.through += shift;
    }
    for to_camera in fit.to_camera.iter_mut().skip(1) {
        *to_camera *= Translation3::from(-shift);
    }
    fit
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Structure, init::blank_fit, observations::Observations};
    use nalgebra::Point3;

    #[test]
    fn a_flat_part_looks_the_same_from_another_distance() {
        let structure = Structure {
            parent: vec![None],
            link_of_track: vec![Some(0); 3],
            kinds: vec![mechanism::JointKind::Rotating],
            drives: vec![vec![(0, 1.0)]],
            notes: vec![None],
        };
        let seen = Observations {
            picture_sizes: vec![[1280.0, 720.0]],
            motors: vec![vec![0.0]],
            tracks: vec![],
        };
        let mut near = blank_fit(&seen, &structure, 0.95, false, 0.3);
        near.points = [[0.1, 0.2], [-0.2, 0.1], [0.0, -0.1]]
            .map(|[x, y]| Some(Point3::new(x, y, 2.0)))
            .to_vec();
        near.solved = vec![true];
        let far = dolly(&near, 1.5);
        for (one, other) in near
            .points
            .iter()
            .flatten()
            .zip(far.points.iter().flatten())
        {
            let [a, b] = [(&near, one), (&far, other)].map(|(fit, p)| fit.lenses[0].project(p));
            assert!((a.unwrap() - b.unwrap()).norm() < 1e-6);
            assert!((other.z - 3.0).abs() < 1e-9);
        }
    }
}
