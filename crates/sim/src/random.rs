//! Random serial arms (one chain of joints) with known answers.

use crate::arm::{ArmDesign, Segment, chain};
use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use rand::{RngExt, SeedableRng, rngs::StdRng};

/// A random arm whose motors turn their joints through gears, from half to twice
/// as far as the motor turns.
pub fn random_geared_arm(seed: u64, joints: usize) -> ArmDesign {
    let mut design = random_arm(seed, joints);
    let mut rng = StdRng::seed_from_u64(seed ^ 0x6EA2);
    for term in &mut design.mechanism.actuation.terms {
        term.ratio *= 2.0_f64.powf(rng.random_range(-1.0..1.0));
    }
    design
}

/// The same seed always gives the same arm. Neighboring axes are at least 25
/// degrees apart about half the time and parallel the other half, as on real arms.
pub fn random_arm(seed: u64, joints: usize) -> ArmDesign {
    let mut rng = StdRng::seed_from_u64(seed);
    let mut length: f64 = 0.05;
    let mut radius: f64 = 0.03;
    let mut axis: Vector3<f64> = Vector3::z();
    let segments = (0..joints)
        .map(|index| {
            if index > 0 && (index == 1 || rng.random_bool(0.6)) {
                axis = if axis.z.abs() > 0.5 {
                    let angle: f64 = rng.random_range(0.0..std::f64::consts::TAU);
                    Vector3::new(angle.cos(), angle.sin(), 0.0)
                } else {
                    Vector3::z()
                };
            }
            let tilt = Vector3::from_fn(|_, _| rng.random_range(-0.05..0.05));
            let side = [rng.random_range(-0.01..0.01), rng.random_range(-0.01..0.01)];
            let origin = Isometry3::from_parts(
                Translation3::new(side[0], side[1], length),
                UnitQuaternion::from_scaled_axis(tilt),
            );
            length = rng.random_range(0.05..0.14);
            radius = (radius * rng.random_range(0.8..0.98)).max(0.010);
            Segment {
                axis,
                origin,
                length,
                radius,
                range: [rng.random_range(-2.4..-1.2), rng.random_range(1.2..2.4)],
                ratio: if rng.random_bool(0.5) { 1.0 } else { -1.0 },
                offset: rng.random_range(-0.4..0.4),
            }
        })
        .collect();
    chain((0.05, 0.045), segments)
}
