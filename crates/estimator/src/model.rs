//! The unknowns of the fit. Everything is expressed in the frame of the first
//! camera, at the reference pose, in units that the camera cannot tell apart
//! from any other scale.

use crate::{Screw, Structure};
use mechanism::Lens;
use nalgebra::{DMatrix, Isometry3, Point3, Translation3, UnitQuaternion, Vector3};

/// Numbers per camera: focal length (as a logarithm), two for distortion.
pub(crate) const LENS_SIZE: usize = 3;
const PLACE_SIZE: usize = 6;
pub(crate) const CAMERA_SIZE: usize = LENS_SIZE + PLACE_SIZE;
/// Numbers per joint: two for the axis direction, two for its place and one for
/// the gear ratio (as a logarithm).
pub(crate) const SCREW_SIZE: usize = 5;

#[derive(Clone, Debug)]
pub struct Fit {
    pub structure: Structure,
    pub lenses: Vec<Lens>,
    /// Takes a point from the first camera's frame to each camera's frame.
    pub to_camera: Vec<Isometry3<f64>>,
    pub screws: Vec<Screw>,
    /// Joint movement for each unit of motor movement. Always positive; the axis
    /// direction carries the sense of rotation.
    pub ratios: Vec<f64>,
    /// Whether each ratio is free. Otherwise the motor drives its joint directly.
    pub geared: Vec<bool>,
    /// Whether each joint was seen well enough to solve. The screw of an unsolved
    /// joint means nothing.
    pub solved: Vec<bool>,
    /// For a joint with a second possible answer, the angle between the two axes.
    pub rivals: Vec<Option<f64>>,
    /// Place of each track's point at the reference pose.
    pub points: Vec<Option<Point3<f64>>>,
    /// How far apart (radians) parts of the data put each joint's axis.
    pub disagreement: Vec<f64>,
    /// Usual distance between seen and predicted pixels.
    pub pixel_error: f64,
    /// Usual error of the point tracker, in pixels.
    pub noise: f64,
    /// Covariance of the camera and screw numbers, in the order of `apply`.
    pub covariance: Option<DMatrix<f64>>,
}

/// Parts of the data that put an axis this far apart (radians) do not agree. In 77
/// solutions of two arms with real shapes, 183 joints passed both limits. 180 of them
/// were right to within 2 degrees and none was wrong by more than 5.
const DISAGREE: f64 = 0.035;

/// An answer that misses the pictures by more than this many times the tracking error
/// does not explain them. Right answers for arms with real shapes missed by up to 1.9
/// times that error, and bare arms made of plain bars by at least 2 times.
const UNEXPLAINED: f64 = 2.0;

impl Fit {
    /// Why a joint must not be trusted, in words for the user, or `None` when it
    /// can be. A joint is never surer than the joints that carry it.
    pub fn doubt(&self, motor: usize) -> Option<&'static str> {
        let chain = self.structure.chain(motor);
        if chain.iter().any(|&m| !self.solved[m]) {
            Some("the camera cannot see this part well enough")
        } else if self.pixel_error > UNEXPLAINED * self.noise
            || self.mostly_disagrees()
            || chain.iter().any(|&m| self.disagrees(m))
        {
            Some("the surface is too plain to follow; add a sticker or a few pen marks")
        } else if self.rivals[motor].is_some() {
            Some("two answers fit equally well; move the camera to the side")
        } else {
            None
        }
    }

    fn disagrees(&self, motor: usize) -> bool {
        self.disagreement[motor] > DISAGREE
    }

    /// All joints share the camera and its lens. When most of them disagree, that
    /// shared part is wrong, and with it every joint.
    fn mostly_disagrees(&self) -> bool {
        let solved = || (0..self.solved.len()).filter(|&m| self.solved[m]);
        2 * solved().filter(|&m| self.disagrees(m)).count() > solved().count()
    }

    pub(crate) fn shared_size(&self) -> usize {
        self.lenses.len() * CAMERA_SIZE + self.screws.len() * SCREW_SIZE
    }

    pub(crate) fn screw_start(&self, motor: usize) -> usize {
        self.lenses.len() * CAMERA_SIZE + motor * SCREW_SIZE
    }

    /// Whether every joint that carries the track's point is solved.
    pub(crate) fn uses(&self, track: usize) -> bool {
        self.points[track].is_some()
            && self.structure.link_of_track[track]
                .is_some_and(|link| self.structure.chain(link).iter().all(|&m| self.solved[m]))
    }

    pub(crate) fn apply(&self, shared: &[f64], points: &[Option<Vector3<f64>>]) -> Self {
        let mut next = self.clone();
        for (camera, change) in shared
            .chunks(CAMERA_SIZE)
            .take(self.lenses.len())
            .enumerate()
        {
            let lens = &mut next.lenses[camera];
            lens.focal *= change[0].clamp(-0.5, 0.5).exp();
            lens.radial[0] += change[1];
            lens.radial[1] += change[2];
            let turn = UnitQuaternion::from_scaled_axis(Vector3::from_column_slice(&change[3..6]));
            let shift = Translation3::new(change[6], change[7], change[8]);
            next.to_camera[camera] = shift * turn * self.to_camera[camera];
        }
        for (motor, screw) in next.screws.iter_mut().enumerate() {
            let start = self.screw_start(motor);
            *screw = screw.adjusted([0, 1, 2, 3].map(|i| shared[start + i]));
            next.ratios[motor] *= shared[start + 4].clamp(-0.3, 0.3).exp();
        }
        for (point, change) in next.points.iter_mut().zip(points) {
            if let (Some(point), Some(change)) = (point, change) {
                *point += change;
            }
        }
        next
    }

    /// Changes the unit of length. Every picture stays the same.
    pub(crate) fn rescale(&mut self, factor: f64) {
        for place in &mut self.to_camera {
            place.translation.vector *= factor;
        }
        for screw in &mut self.screws {
            screw.through *= factor;
        }
        for point in self.points.iter_mut().flatten() {
            *point *= factor;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fit(disagreement: [f64; 3]) -> Fit {
        Fit {
            structure: Structure {
                parent: vec![None; 3],
                link_of_track: vec![],
            },
            lenses: vec![],
            to_camera: vec![],
            screws: vec![],
            ratios: vec![1.0; 3],
            geared: vec![false; 3],
            solved: vec![true; 3],
            rivals: vec![None; 3],
            points: vec![],
            disagreement: disagreement.to_vec(),
            pixel_error: 0.3,
            noise: 0.4,
            covariance: None,
        }
    }

    #[test]
    fn one_joint_in_doubt_leaves_the_others_known() {
        let fit = fit([0.02, 0.02, 0.5]);
        assert!(fit.doubt(0).is_none() && fit.doubt(2).is_some());
    }

    #[test]
    fn no_joint_is_known_when_most_disagree() {
        let fit = fit([0.02, 0.5, 0.5]);
        assert!((0..3).all(|motor| fit.doubt(motor).is_some()));
    }

    #[test]
    fn no_joint_is_known_when_the_pictures_are_not_explained() {
        let fit = Fit {
            pixel_error: 0.9,
            ..fit([0.02; 3])
        };
        assert!((0..3).all(|motor| fit.doubt(motor).is_some()));
    }
}
