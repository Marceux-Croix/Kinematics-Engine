//! Exact point tracks: what a perfect tracker would report. For tests only.

use crate::ArmDesign;
use mechanism::{CameraModel, link_poses};
use nalgebra::{Isometry3, Point3, Vector3};
use rand::{RngExt, SeedableRng, rngs::StdRng};

/// A point on the surface of a link.
pub struct SurfacePoint {
    pub link: usize,
    /// Place in the frame of the link.
    pub place: Point3<f64>,
    /// Direction away from the surface, in the frame of the link.
    outward: Vector3<f64>,
}

/// Points spread at random over each moving link.
pub fn surface_points(design: &ArmDesign, per_link: usize, seed: u64) -> Vec<SurfacePoint> {
    let mut rng = StdRng::seed_from_u64(seed);
    let links = design.mechanism.links.iter().enumerate().skip(1);
    links
        .flat_map(|(link, body)| {
            let (start, end, radius) = body.shape[0];
            (0..per_link)
                .map(|_| {
                    let angle: f64 = rng.random_range(0.0..std::f64::consts::TAU);
                    let outward = Vector3::new(angle.cos(), angle.sin(), 0.0);
                    let along = start + (end - start) * rng.random_range(0.0..1.0);
                    SurfacePoint {
                        link,
                        place: along + outward * radius,
                        outward,
                    }
                })
                .collect::<Vec<_>>()
        })
        .collect()
}

/// Where the camera sees each point, or `None` when the point faces away, is
/// behind another link or is outside the picture.
pub fn see_points(
    design: &ArmDesign,
    camera: &CameraModel,
    size: [f64; 2],
    joints: &[f64],
    points: &[SurfacePoint],
) -> Vec<Option<[f64; 2]>> {
    let poses = link_poses(&design.mechanism, joints).expect("valid design");
    let eye = Point3::from(camera.pose.value.translation.vector);
    points
        .iter()
        .map(|point| {
            let place = poses[point.link] * point.place;
            let toward_eye = (eye - place).normalize();
            let facing = (poses[point.link] * point.outward).dot(&toward_eye) > 0.15;
            let pixel = camera.project(&place)?;
            let inside = (0.0..size[0]).contains(&pixel.x) && (0.0..size[1]).contains(&pixel.y);
            (facing && inside && !hidden(design, &poses, point.link, &place, &eye))
                .then_some([pixel.x, pixel.y])
        })
        .collect()
}

/// Returns whether clutter or another link is between the point and the eye.
fn hidden(
    design: &ArmDesign,
    poses: &[Isometry3<f64>],
    own_link: usize,
    place: &Point3<f64>,
    eye: &Point3<f64>,
) -> bool {
    let behind = |start: &Point3<f64>, end: &Point3<f64>, radius: f64| {
        segment_distance(place, eye, start, end) < radius
    };
    let mut clutter = design.clutter.iter();
    let links = design.mechanism.links.iter().enumerate();
    clutter.any(|(start, end, radius)| behind(start, end, *radius))
        || links
            .filter(|(link, _)| *link != own_link)
            .flat_map(|(link, body)| body.shape.iter().map(move |shape| (link, shape)))
            .any(|(link, (start, end, radius))| {
                let (start, end) = (poses[link] * start, poses[link] * end);
                behind(&start, &end, *radius)
            })
}

/// Shortest distance between two line segments.
fn segment_distance(a: &Point3<f64>, b: &Point3<f64>, c: &Point3<f64>, d: &Point3<f64>) -> f64 {
    let (ab, cd, ca) = (b - a, d - c, a - c);
    let (e, f, g) = (ab.norm_squared(), cd.norm_squared(), ab.dot(&cd));
    let (h, i) = (ab.dot(&ca), cd.dot(&ca));
    let denominator = e * f - g * g;
    let mut s = if denominator > 1e-12 {
        ((g * i - h * f) / denominator).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let t = ((g * s + i) / f).clamp(0.0, 1.0);
    s = ((g * t - h) / e).clamp(0.0, 1.0);
    ((a + ab * s) - (c + cd * t)).norm()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn segment_distance_handles_crossing_and_end_cases() {
        let p = Point3::new;
        let (a, b) = (p(-1.0, 0.0, 0.0), p(1.0, 0.0, 0.0));
        assert!(
            (segment_distance(&a, &b, &p(0.0, -1.0, 0.5), &p(0.0, 1.0, 0.5)) - 0.5).abs() < 1e-12
        );
        assert!(
            (segment_distance(&a, &b, &p(3.0, 0.0, 0.0), &p(5.0, 0.0, 0.0)) - 2.0).abs() < 1e-12
        );
    }
}
