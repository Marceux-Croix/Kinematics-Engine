//! What the program saw and what the motors reported, pose by pose.

use serde::{Deserialize, Serialize};

/// One surface point followed by one camera.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Track {
    pub camera: usize,
    /// Pixel in each pose. `None` where the point was hidden or lost.
    pub pixels: Vec<Option<[f64; 2]>>,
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
                })
                .collect(),
        }
    }

    /// Poses in which only `motor` has moved away from the reference pose.
    pub fn poses_of_motor_alone(&self, motor: usize) -> Vec<usize> {
        const STILL: f64 = 2e-3;
        (1..self.motors.len())
            .filter(|&pose| {
                (0..self.motor_count())
                    .all(|other| (self.moved(pose, other).abs() > STILL) == (other == motor))
            })
            .collect()
    }
}
