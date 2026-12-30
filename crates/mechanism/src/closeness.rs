//! How close the parts of a machine come to each other at the positions that it surely takes.

use crate::Mechanism;
use nalgebra::Point3;

/// Places on the range of each joint.
const LOOKS: usize = 9;

/// All joints at zero, and then every joint alone at places over its range. The learning
/// routine moves the machine this way, so its parts can be as close as they are there.
pub fn usual_positions(mechanism: &Mechanism) -> Vec<Vec<f64>> {
    let zero = vec![0.0; mechanism.joints.len()];
    let mut poses = vec![zero.clone()];
    for (joint, about) in mechanism.joints.iter().enumerate() {
        let [low, high] = about.range.value;
        poses.extend((0..LOOKS).map(|look| {
            let mut pose = zero.clone();
            pose[joint] = low + (high - low) * look as f64 / (LOOKS - 1) as f64;
            pose
        }));
    }
    poses
}

/// Shortest distance between two line segments, each given by its two ends.
pub fn segment_distance([a, b]: [&Point3<f64>; 2], [c, d]: [&Point3<f64>; 2]) -> f64 {
    let (ab, cd, ca) = (b - a, d - c, a - c);
    let (e, f) = (ab.norm_squared().max(1e-18), cd.norm_squared().max(1e-18));
    let (g, h, i) = (ab.dot(&cd), ab.dot(&ca), cd.dot(&ca));
    let denominator = e * f - g * g;
    let mut s = if denominator > 1e-12 * e * f {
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
    fn segments_have_the_expected_distance() {
        let [a, b] = [[0.0; 3], [1.0, 0.0, 0.0]].map(Point3::from);
        let away = |c: [f64; 3], d: [f64; 3]| {
            segment_distance([&a, &b], [&Point3::from(c), &Point3::from(d)])
        };
        let close = |found: f64, wanted: f64| assert!((found - wanted).abs() < 1e-9, "{found}");
        close(away([0.5, 1.0, -1.0], [0.5, 1.0, 1.0]), 1.0);
        close(away([0.0, 0.5, 0.0], [1.0, 0.5, 0.0]), 0.5);
        close(away([2.0, 0.0, 0.0], [3.0, 0.0, 0.0]), 1.0);
        // Both segments are single places.
        let place = Point3::new(0.0, 3.0, 4.0);
        close(segment_distance([&a, &a], [&place, &place]), 5.0);
    }
}
