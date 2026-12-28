//! The place in space that a click in a picture means.

use mechanism::{CameraModel, Lens};
use nalgebra::{Point3, Vector3};

/// One picture does not say how far away a clicked point is. The click is taken
/// to be as far from the camera as `beside`, which is usually the tip.
pub fn point_under_pixel(
    camera: &CameraModel,
    pixel: [f64; 2],
    beside: &Point3<f64>,
) -> Option<Point3<f64>> {
    let pose = camera.pose.value;
    let depth = pose.inverse_transform_point(beside).z;
    let ray = sight(&camera.lens.value, pixel);
    (depth > 0.0).then(|| pose * Point3::from(ray * depth))
}

/// Direction of a pixel, with length one along the camera's axis. Radial
/// distortion is undone by repeated correction.
fn sight(lens: &Lens, pixel: [f64; 2]) -> Vector3<f64> {
    let seen = [0, 1].map(|axis| (pixel[axis] - lens.center[axis]) / lens.focal);
    let mut ideal = seen;
    for _ in 0..12 {
        let squared = ideal[0] * ideal[0] + ideal[1] * ideal[1];
        let stretch = 1.0 + squared * (lens.radial[0] + squared * lens.radial[1]);
        ideal = seen.map(|value| value / stretch);
    }
    Vector3::new(ideal[0], ideal[1], 1.0)
}
