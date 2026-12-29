//! What the program saw and what the motors reported, pose by pose.

use serde::{Deserialize, Serialize};

/// One surface point followed by one camera.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Track {
    pub camera: usize,
    /// Pixel in each pose. `None` where the point was hidden or lost.
    pub pixels: Vec<Option<[f64; 2]>>,
    /// How many times less exact than usual the pixel is in each pose. A pose without an
    /// entry has a usual one.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub blur: Vec<f64>,
}

impl Track {
    pub fn new(camera: usize, pixels: Vec<Option<[f64; 2]>>) -> Self {
        Self {
            camera,
            pixels,
            blur: vec![],
        }
    }

    pub fn blur_at(&self, pose: usize) -> f64 {
        self.blur.get(pose).copied().unwrap_or(1.0)
    }
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Observations {
    /// Picture width and height of each camera.
    pub picture_sizes: Vec<[f64; 2]>,
    /// Position of every motor in every pose. The first pose is the reference.
    pub motors: Vec<Vec<f64>>,
    pub tracks: Vec<Track>,
}

impl Observations {
    pub fn motor_count(&self) -> usize {
        self.motors.first().map_or(0, Vec::len)
    }

    /// Motor movement since the reference pose.
    pub fn moved(&self, pose: usize, motor: usize) -> f64 {
        self.motors[pose][motor] - self.motors[0][motor]
    }

    /// The same tracks with only the given poses. The reference pose comes first.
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

    /// The same data with one more motor, which does what `motor` does.
    pub(crate) fn with_copy_of(&self, motor: usize) -> Self {
        let mut seen = self.clone();
        for pose in &mut seen.motors {
            pose.push(pose[motor]);
        }
        seen
    }

    /// The same data with one more motor, which never moves.
    pub(crate) fn with_still_motor(&self) -> Self {
        let mut seen = self.clone();
        for pose in &mut seen.motors {
            pose.push(0.0);
        }
        seen
    }

    /// Whether one of them is a copy of the other.
    pub(crate) fn are_copies(&self, motor: usize, other: usize) -> bool {
        self.motors.iter().all(|pose| pose[motor] == pose[other])
    }

    /// Poses in which only `motor`, with its copies, has moved away from the reference pose.
    pub fn poses_of_motor_alone(&self, motor: usize) -> Vec<usize> {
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
