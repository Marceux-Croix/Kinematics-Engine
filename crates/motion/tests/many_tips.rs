//! Several tips at once, on the simulated hand.

use mechanism::{Mechanism, link_poses};
use motion::*;
use nalgebra::{Isometry3, Point3, Unit, UnitQuaternion, Vector3};
use rand::{RngExt, SeedableRng, rngs::StdRng};
use sim::design_by_name;
use std::time::Instant;

fn hand() -> (Mechanism, Vec<f64>) {
    let design = design_by_name("leap").unwrap();
    (design.mechanism, design.start)
}

/// Random poses without contact, with where their tips are.
fn reachable(model: &Mechanism, count: usize) -> Vec<Vec<(usize, Point3<f64>)>> {
    let around = Surroundings::default();
    let checker = ContactChecker::new(model, &around, 0.001);
    let tips = find_tips(model);
    let mut random = StdRng::seed_from_u64(5);
    let mut all = vec![];
    while all.len() < count {
        let pose: Vec<f64> = model
            .joints
            .iter()
            .map(|joint| {
                let [low, high] = joint.range.value;
                low + (high - low) * random.random_range(0.05..0.95)
            })
            .collect();
        if checker.is_free(&pose) {
            let places = tips.iter().map(|tip| tip.place(model, &pose).unwrap());
            all.push(places.enumerate().collect());
        }
    }
    all
}

#[test]
fn each_branch_has_its_tip_and_a_chain_has_one() {
    let (model, _) = hand();
    let links: Vec<usize> = find_tips(&model).iter().map(|tip| tip.link.0).collect();
    assert_eq!(links, [4, 8, 12, 16]);
    for name in ["desktop", "so101", "cr10"] {
        let arm = design_by_name(name).unwrap().mechanism;
        assert_eq!(find_tips(&arm), Vec::from_iter(find_tip(&arm)), "{name}");
    }
}

/// The acceptance test of M6 on the true model: 200 reachable sets of four targets,
/// each within 0.1 mm, without contact and within 100 ms.
#[test]
fn four_tips_reach_their_targets_together() {
    let (model, start) = hand();
    let around = Surroundings::default();
    let checker = ContactChecker::new(&model, &around, 0.001);
    let tips = find_tips(&model);
    let (mut worst, mut slowest) = (0.0_f64, 0.0_f64);
    let mut failed = vec![];
    for (number, targets) in reachable(&model, 200).iter().enumerate() {
        let begun = Instant::now();
        let goal = tip_goals(&model, &checker, targets, &start);
        slowest = slowest.max(begun.elapsed().as_secs_f64());
        match goal {
            Ok(pose) => {
                assert!(checker.is_free(&pose));
                for (joint, position) in model.joints.iter().zip(&pose) {
                    let [low, high] = joint.range.value;
                    assert!((low..=high).contains(position));
                }
                for &(tip, target) in targets {
                    let place = tips[tip].place(&model, &pose).unwrap();
                    worst = worst.max((place - target).norm());
                }
            }
            Err(error) => failed.push((number, error)),
        }
    }
    println!(
        "worst miss {:.4} mm, slowest {:.1} ms",
        1000.0 * worst,
        1000.0 * slowest
    );
    assert!(failed.is_empty(), "{failed:?}");
    assert!(worst < 1e-4, "{worst}");
    assert!(slowest < 0.1, "{slowest}");
}

#[test]
fn the_answer_names_the_tip_that_cannot_get_there() {
    let (model, start) = hand();
    let around = Surroundings::default();
    let checker = ContactChecker::new(&model, &around, 0.001);
    let tips = find_tips(&model);
    let here = tips[0].place(&model, &start).unwrap();
    let far = here + Vector3::new(0.0, 0.0, 1.0);
    let other = tips[1].place(&model, &start).unwrap();
    let answer = tip_goals(&model, &checker, &[(1, other), (2, far)], &start);
    assert_eq!(answer, Err(NoReach::TipTooFar(2)));
    let answer = tip_goals(&model, &checker, &[(7, far)], &start);
    assert_eq!(answer, Err(NoReach::NoSuchTip(7)));
}

/// The hand as a learning run might find it: each axis off by half a degree and
/// each joint place by 1%.
fn rough(model: &Mechanism, random: &mut StdRng) -> Mechanism {
    let mut rough = model.clone();
    let mut direction = || {
        let mut side = |_| random.random_range(-1.0..1.0);
        Unit::new_normalize(Vector3::from_fn(|i, _| side(i)))
    };
    for joint in &mut rough.joints {
        let off = UnitQuaternion::from_axis_angle(&direction(), 0.5_f64.to_radians());
        joint.axis.value = off * joint.axis.value;
        let place = joint.origin.value.translation.vector;
        let shift = direction().into_inner() * (0.01 * place.norm());
        joint.origin.value =
            Isometry3::from_parts((place + shift).into(), joint.origin.value.rotation);
    }
    rough
}

#[test]
fn a_rough_model_misses_by_little() {
    let (truth, start) = hand();
    let model = rough(&truth, &mut StdRng::seed_from_u64(9));
    let around = Surroundings::default();
    let checker = ContactChecker::new(&model, &around, 0.001);
    let tips = find_tips(&truth);
    let mut misses = vec![];
    let mut refused = 0;
    for targets in reachable(&truth, 200) {
        let Ok(pose) = tip_goals(&model, &checker, &targets, &start) else {
            refused += 1;
            continue;
        };
        let poses = link_poses(&truth, &pose).unwrap();
        let off = targets
            .iter()
            .map(|&(tip, target)| (poses[tips[tip].link.0] * tips[tip].point - target).norm());
        misses.extend(off);
    }
    misses.sort_by(f64::total_cmp);
    let at = |share: f64| 1000.0 * misses[((misses.len() - 1) as f64 * share) as usize];
    println!(
        "rough model: median {:.2} mm, 95% {:.2} mm, worst {:.2} mm, {refused} of 200 refused",
        at(0.5),
        at(0.95),
        at(1.0)
    );
    assert!(at(1.0) < 5.0);
}
