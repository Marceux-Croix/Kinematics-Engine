//! A solved camera: its lens and its place relative to the mechanism.

use crate::learned::Learned;
use nalgebra::{Isometry3, Point2, Point3};
use serde::{Deserialize, Serialize};

/// Pinhole lens with radial distortion. Lengths are in pixels.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Lens {
    pub focal: f64,
    pub center: [f64; 2],
    pub radial: [f64; 2],
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CameraModel {
    pub name: String,
    pub lens: Learned<Lens>,
    /// Pose of the camera in the root frame. The camera looks along +z, with x
    /// to the right and y down in the picture.
    pub pose: Learned<Isometry3<f64>>,
}

impl Lens {
    /// Pixel of a point in the camera frame. `None` when it is behind the camera.
    pub fn project(&self, point: &Point3<f64>) -> Option<Point2<f64>> {
        if point.z <= 1e-9 {
            return None;
        }
        let (x, y) = (point.x / point.z, point.y / point.z);
        let squared = x * x + y * y;
        let stretch = 1.0 + squared * (self.radial[0] + squared * self.radial[1]);
        Some(Point2::new(
            self.center[0] + self.focal * stretch * x,
            self.center[1] + self.focal * stretch * y,
        ))
    }
}

impl CameraModel {
    pub fn project(&self, point_in_root: &Point3<f64>) -> Option<Point2<f64>> {
        let point = self.pose.value.inverse_transform_point(point_in_root);
        self.lens.value.project(&point)
    }
}
