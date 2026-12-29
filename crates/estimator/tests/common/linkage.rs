//! Films four-bar linkages and the open machines that look like them.

use super::*;
use estimator::{Fit, find_structure, fit, to_mechanism};
use mechanism::{Drive, Mechanism, MotorAddress};
use nalgebra::Point3;
use rand::{RngExt, SeedableRng, rngs::StdRng};
use sim::{ArmDesign, Coupling, Linkage, webcam};

pub const NOISE: f64 = 0.3;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Verdict {
    Closed,
    Geared,
    Unknown,
}

pub fn linkage(design: &ArmDesign) -> &Linkage {
    match &design.coupling {
        Coupling::Linked(linkage) => linkage,
        Coupling::Serial => panic!("not a linkage"),
    }
}

/// Films the machine from about half a meter while its motor visits `turns`.
pub fn watch_linkage(design: ArmDesign, seed: u64, turns: &[f64]) -> Case {
    watch_from(design, seed, turns, &[0.0])
}

/// The same with a camera for each of `beside`, turned that many degrees around the machine.
pub fn watch_from(design: ArmDesign, seed: u64, turns: &[f64], beside: &[f64]) -> Case {
    let mut rng = StdRng::seed_from_u64(seed ^ 0x4BA5);
    let around = rng.random_range(5.0..90.0_f64).to_radians();
    let up = rng.random_range(10.0..35.0_f64).to_radians();
    let middle = Point3::new(-0.04, 0.03, 0.12);
    let camera = |beside: &f64| {
        let around = around + beside.to_radians();
        let eye =
            nalgebra::Vector3::new(around.cos() * up.cos(), around.sin() * up.cos(), up.sin());
        webcam(
            "test",
            middle + eye * 0.5,
            middle,
            55.0,
            SIZE.map(|s| s as u32),
        )
    };
    let motors: Vec<Vec<f64>> = turns.iter().map(|turn| vec![*turn]).collect();
    let poses = motors.iter().map(|m| linkage(&design).joints(m)).collect();
    let reported = turns.iter().map(|turn| vec![turn + 0.4]).collect();
    film_points(
        design,
        seed,
        beside.iter().map(camera).collect(),
        NOISE,
        &mut rng,
        poses,
        reported,
        60,
    )
}

/// The start, steps to both sides, and some turns between them.
pub fn turns(reach: f64) -> Vec<f64> {
    let steps = (1..=5).flat_map(|step| [-1.0, 1.0].map(|way| way * reach * f64::from(step) / 5.0));
    let more = (0..12).map(|n| reach * (1.7 * f64::from(n) + 0.3).sin());
    std::iter::once(0.0).chain(steps).chain(more).collect()
}

pub fn learn(case: &Case) -> (Fit, Mechanism, Verdict) {
    let fit = fit(&case.seen, &find_structure(&case.seen, NOISE), NOISE).unwrap();
    let model = to_mechanism(&fit, &case.seen, &[MotorAddress("1".into())]);
    model.validate().unwrap();
    let is_known = |drive: Drive| {
        let joints = model.joints.iter().filter(|joint| joint.drive == drive);
        joints.filter(|joint| joint.axis.is_known()).count()
    };
    let verdict = if model.loops.len() == 1 && is_known(Drive::Passive) == 2 {
        Verdict::Closed
    } else if model.loops.is_empty() && is_known(Drive::Active) == 3 {
        Verdict::Geared
    } else {
        Verdict::Unknown
    };
    (fit, model, verdict)
}
