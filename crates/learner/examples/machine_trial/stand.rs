//! Finds how much farther from the camera the real machine stands than the learned one. The camera
//! hardly shows this distance, and it is no part of the machine.

use nalgebra::{Isometry3, Point3, Vector3};

/// One spot of the learned machine, in its real size and in the frame of the camera, before and
/// after a motion, and the real motion of the same link.
pub struct Moved {
    pub from: Point3<f64>,
    pub to: Point3<f64>,
    pub real: Isometry3<f64>,
}

/// The shift along the line of sight with which the learned motions fit the real ones best. A
/// shifted machine turns about other places, so its spots end elsewhere.
pub fn distance(moves: &[Moved]) -> Vector3<f64> {
    let sum: Vector3<f64> = moves.iter().map(|moved| moved.from.coords).sum();
    let Some(away) = sum.try_normalize(0.0) else {
        return Vector3::zeros();
    };
    let (both, own) = moves.iter().fold((0.0, 0.0), |(both, own), moved| {
        let by = away - moved.real * away;
        let miss = moved.real * moved.from - moved.to;
        (both + by.dot(&miss), own + by.norm_squared())
    });
    away * if own > 0.0 { both / own } else { 0.0 }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_machine_learned_too_near_is_moved_back_exactly() {
        let spots = [[-0.02, 0.01, 0.5], [0.03, -0.02, 0.52], [-0.01, 0.01, 0.48]];
        let middle: Vector3<f64> = spots.iter().map(|spot| Vector3::from(*spot)).sum();
        let farther = middle.normalize() * 0.0137;
        let turns = [[0.9, 0.0, 0.0], [0.0, -0.6, 0.2], [0.3, 0.3, 0.8]];
        let mut moves = vec![];
        for spot in spots {
            for turn in turns {
                let real = Isometry3::new(Vector3::new(0.01, 0.2, -0.1), turn.into());
                let from = Point3::from(spot);
                let to = real * (from + farther) - farther;
                moves.push(Moved { from, to, real });
            }
        }
        assert!((distance(&moves) - farther).norm() < 1e-9);
    }
}
