//! Still things that lie around the arm: pens, cans, cables and boxes, all drawn as
//! rounded bars.

use nalgebra::{Point3, Vector3};
use rand::{RngExt, SeedableRng, rngs::StdRng};

/// Two ends and a radius, in the root frame.
pub type Bar = (Point3<f64>, Point3<f64>, f64);

/// The arm stands in the middle of a free circle of this radius, in meters. Things
/// lie outside it, so they do not hide much of the arm.
const FREE: f64 = 0.24;
const FARTHEST: f64 = 0.75;

/// A desk full of things with marks and colors of their own.
pub fn desk_clutter(seed: u64, count: usize) -> Vec<Bar> {
    let mut rng = StdRng::seed_from_u64(seed);
    (0..count)
        .map(|_| {
            let angle: f64 = rng.random_range(0.0..std::f64::consts::TAU);
            let away = rng.random_range(FREE..FARTHEST);
            let radius = rng.random_range(0.004..0.035);
            let start = Point3::new(away * angle.cos(), away * angle.sin(), radius);
            let upright = rng.random_bool(0.25);
            let length = rng.random_range(0.04..0.16);
            let lies: f64 = rng.random_range(0.0..std::f64::consts::TAU);
            let along = if upright {
                Vector3::z()
            } else {
                Vector3::new(lies.cos(), lies.sin(), 0.0)
            };
            (start, start + along * length, radius)
        })
        .collect()
}
