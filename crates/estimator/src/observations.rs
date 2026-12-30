//! The data of a learning run: what the cameras saw and what the motors reported, pose by pose.
//!
//! A pose is one position of the whole machine at which pictures were taken. Pose 0 is the
//! reference pose. All motor movements count from there. The other modules never see pictures,
//! only these numbers.

use serde::{Deserialize, Serialize};

/// One surface point that one camera followed through all poses.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Track {
    /// The number of the camera, which is its place in `Observations::picture_sizes`.
    pub camera: usize,
    /// The pixel (x, y) in each pose. `None` where the point was hidden or lost.
    pub pixels: Vec<Option<[f64; 2]>>,
    /// How many times less exact than usual the pixel is in each pose. A pose without an entry
    /// counts as 1, a usual pixel.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub blur: Vec<f64>,
}

impl Track {
    /// Returns a track whose pixels all have the usual exactness.
    pub fn new(camera: usize, pixels: Vec<Option<[f64; 2]>>) -> Self {
        Self {
            camera,
            pixels,
            blur: vec![],
        }
    }

    /// Returns how many times less exact than usual the pixel of a pose is.
    pub fn blur_at(&self, pose: usize) -> f64 {
        self.blur.get(pose).copied().unwrap_or(1.0)
    }
}

/// All data of a learning run.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Observations {
    /// Width and height of the picture of each camera, in pixels.
    pub picture_sizes: Vec<[f64; 2]>,
    /// The position of every motor in every pose: `motors[pose][motor]`, in the unit of the
    /// motor (usually radians). The first pose is the reference pose.
    pub motors: Vec<Vec<f64>>,
    /// The followed points of all cameras. Each one has a pixel entry for every pose.
    pub tracks: Vec<Track>,
}

impl Observations {
    /// Returns the number of motors. In data from `Structure::as_joints` it is the number of
    /// joints.
    pub fn motor_count(&self) -> usize {
        self.motors.first().map_or(0, Vec::len)
    }

    /// Returns how far a motor is from its position in the reference pose.
    pub fn moved(&self, pose: usize, motor: usize) -> f64 {
        self.motors[pose][motor] - self.motors[0][motor]
    }

    /// Returns the same tracks with only the given poses. The reference pose is added in the
    /// first place, so `poses` must not contain it.
    pub(crate) fn only_poses(&self, poses: impl IntoIterator<Item = usize>) -> Self {
        let kept: Vec<usize> = std::iter::once(0).chain(poses).collect();
        Self {
            picture_sizes: self.picture_sizes.clone(),
            motors: kept.iter().map(|&pose| self.motors[pose].clone()).collect(),
            tracks: self
                .tracks
                .iter()
                .map(|track| Track {
                    camera: track.camera,
                    pixels: kept.iter().map(|&pose| track.pixels[pose]).collect(),
                    blur: kept.iter().map(|&pose| track.blur_at(pose)).collect(),
                })
                .collect(),
        }
    }

    /// Returns the same data with one more motor at the end, which always moves as `motor`
    /// does. It serves a second joint on the same motor.
    pub(crate) fn with_copy_of(&self, motor: usize) -> Self {
        let mut seen = self.clone();
        for pose in &mut seen.motors {
            pose.push(pose[motor]);
        }
        seen
    }

    /// Returns the same data with one more motor at the end, which never moves. It holds the
    /// column of a joint without a motor.
    pub(crate) fn with_still_motor(&self) -> Self {
        let mut seen = self.clone();
        for pose in &mut seen.motors {
            pose.push(0.0);
        }
        seen
    }

    /// Returns whether two motors have the same position in every pose, as `with_copy_of` makes
    /// them.
    pub(crate) fn are_copies(&self, motor: usize, other: usize) -> bool {
        self.motors.iter().all(|pose| pose[motor] == pose[other])
    }

    /// Returns the poses in which only `motor`, together with its copies, has left the
    /// reference pose.
    pub fn poses_of_motor_alone(&self, motor: usize) -> Vec<usize> {
        /// A motor that is nearer to its reference position than this (in its own unit) stands
        /// still.
        const STILL: f64 = 2e-3;
        let own: Vec<bool> = (0..self.motor_count())
            .map(|other| other == motor || self.are_copies(motor, other))
            .collect();
        let is_alone = |&pose: &usize| {
            let mut motors = (0..self.motor_count()).zip(&own);
            motors.all(|(other, own)| (self.moved(pose, other).abs() > STILL) == *own)
        };
        (1..self.motors.len()).filter(is_alone).collect()
    }
}
