//! Selects looks at one part that differ from each other.
//!
//! Many pictures show a part from the same side, because only parts after it moved. They
//! repeat the same errors, so they count as one look.

use nalgebra::Isometry3;

/// Two looks differ when the part turned by this angle against the camera, in radians.
const TURNED: f64 = 0.052;
/// They also differ when it moved by this share of the machine's size.
const MOVED: f64 = 0.02;

/// Returns the indices of poses that all differ from each other. `poses` holds the pose of the
/// part in the frame of the camera, for each picture. `size` is the size of the machine.
pub(crate) fn different(poses: &[Isometry3<f64>], size: f64) -> Vec<usize> {
    let mut chosen: Vec<usize> = vec![];
    for (index, pose) in poses.iter().enumerate() {
        let repeats = |&other: &usize| {
            let other: &Isometry3<f64> = &poses[other];
            let moved = (pose.translation.vector - other.translation.vector).norm();
            moved < MOVED * size && pose.rotation.angle_to(&other.rotation) < TURNED
        };
        if !chosen.iter().any(repeats) {
            chosen.push(index);
        }
    }
    chosen
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::Vector3;

    #[test]
    fn a_repeated_look_counts_once() {
        let turned = |angle: f64| Isometry3::rotation(Vector3::z() * angle);
        let moved = Isometry3::translation(0.1, 0.0, 0.0);
        let poses = [turned(0.0), turned(0.01), turned(0.1), moved, turned(0.0)];
        assert_eq!(different(&poses, 1.0), [0, 2, 3]);
    }
}
