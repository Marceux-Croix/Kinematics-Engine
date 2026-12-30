//! The model of one camera: its lens and its place relative to the machine.

use crate::learned::Learned;
use nalgebra::{Isometry3, Point2, Point3};
use serde::{Deserialize, Serialize};

/// A pinhole lens (the ideal lens of a perspective picture) with radial distortion
/// (the bending that grows toward the edges). Lengths are in pixels.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Lens {
    /// Focal length: a larger value means a narrower view.
    pub focal: f64,
    /// The pixel where the viewing direction meets the picture.
    pub center: [f64; 2],
    /// The two radial distortion coefficients, for the squared and fourth power of the
    /// distance from the center. They have no unit.
    pub radial: [f64; 2],
}

/// One camera that watches the machine: what its lens does and where it stands.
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
    /// Returns the pixel where the camera sees a point given in the root frame (the fixed
    /// coordinate system of the machine). `None` when the point is behind the camera.
    pub fn project(&self, point_in_root: &Point3<f64>) -> Option<Point2<f64>> {
        let point = self.pose.value.inverse_transform_point(point_in_root);
        self.lens.value.project(&point)
    }
}
