//! How exact contacts are: with the true machine, the best spot of the tip and the best plane, how
//! far is the spot from the plane?

use mechanism::{Mechanism, link_poses};
use nalgebra::{Isometry3, Matrix6, Point3, Vector3, Vector6};

/// Contacts, measured with the true machine.
pub struct Measured {
    /// Distance of the spot from the plane at each contact, in the unit of the machine.
    pub misses: Vec<f64>,
    /// The joint positions at which the spot would have been exactly in the plane.
    pub exact: Vec<Vec<f64>>,
}

pub fn measure(truth: &Mechanism, joints: &[Vec<f64>]) -> Measured {
    let last = truth.links.len() - 1;
    let poses: Vec<Isometry3<f64>> = joints
        .iter()
        .map(|at| link_poses(truth, at).unwrap()[last])
        .collect();
    // The plane is z + a x + b y = h, and the spot is weakly held to the end of the link.
    let start = truth.links[last].shape[0].1;
    let mut unknown = Vector6::new(0.0, 0.0, 0.0, start.x, start.y, start.z);
    let rows = |unknown: &Vector6<f64>| -> Vec<(Vector6<f64>, f64)> {
        let normal = Vector3::new(unknown[0], unknown[1], 1.0);
        let spot = Point3::new(unknown[3], unknown[4], unknown[5]);
        let row = |pose: &Isometry3<f64>| {
            let place = pose * spot;
            let own = pose.rotation.inverse() * normal;
            let slope = Vector6::new(place.x, place.y, -1.0, own.x, own.y, own.z);
            (slope, normal.dot(&place.coords) - unknown[2])
        };
        poses.iter().map(row).collect()
    };
    for _ in 0..20 {
        let mut square = Matrix6::identity() * 1e-9;
        let mut pull = Vector6::zeros();
        for (slope, miss) in rows(&unknown) {
            square += slope * slope.transpose();
            pull -= slope * miss;
        }
        unknown += square.cholesky().expect("a positive matrix").solve(&pull);
    }
    let normal = Vector3::new(unknown[0], unknown[1], 1.0);
    let spot = Point3::new(unknown[3], unknown[4], unknown[5]);
    let height =
        |at: &[f64]| normal.dot(&(link_poses(truth, at).unwrap()[last] * spot).coords) - unknown[2];
    let exact = joints.iter().map(|at| {
        let mut at = at.clone();
        for _ in 0..5 {
            let miss = height(&at);
            let slope = |joint: usize| {
                let mut moved = at.clone();
                moved[joint] += 1e-6;
                (height(&moved) - miss) / 1e-6
            };
            let slopes: Vec<f64> = (0..at.len()).map(slope).collect();
            let square: f64 = slopes.iter().map(|slope| slope * slope).sum();
            at.iter_mut()
                .zip(&slopes)
                .for_each(|(at, slope)| *at -= miss * slope / square);
        }
        at
    });
    Measured {
        misses: rows(&unknown).into_iter().map(|(_, miss)| miss).collect(),
        exact: exact.collect(),
    }
}
