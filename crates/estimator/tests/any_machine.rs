//! A survey of random machines: joints of both kinds, branches, motors that share a joint,
//! motors with two joints and motors that move nothing. An answer may be "unknown", but one
//! that is stated as known must be right. Run it with
//! `cargo test --release -p estimator --test any_machine -- --ignored --nocapture`.

mod common;

use common::machine::*;
use estimator::{find_structure, fit, to_mechanism};
use mechanism::{
    JointId,
    JointKind::{Rotating, Sliding},
    MotorAddress, link_poses,
};
use nalgebra::Vector3;
use rand::{RngExt, SeedableRng, rngs::StdRng};
use sim::ArmDesign;

const NOISE: f64 = 0.3;

fn random_machine(rng: &mut StdRng) -> ArmDesign {
    let count = rng.random_range(2..=5);
    let mut parts: Vec<Part> = vec![];
    for index in 0..count {
        let on = match index {
            0 => 0,
            _ if rng.random_bool(0.8) => index,
            _ => rng.random_range(0..index),
        };
        let kind = if rng.random_bool(0.4) {
            Sliding
        } else {
            Rotating
        };
        let mut any = || rng.random_range(-1.0..1.0);
        let axis = [any(), any(), any()];
        let side = [0.05 * any(), 0.05 * any()];
        let up = if on == 0 { 0.04 } else { parts[on - 1].length };
        let length = rng.random_range(0.08..0.16);
        parts.push(part(on, kind, [side[0], side[1], up], axis, length));
    }
    let mut terms = vec![];
    let mut motor = 0;
    for (joint, part) in parts.iter().enumerate() {
        let sense = if rng.random_bool(0.5) { 1.0 } else { -1.0 };
        let rate = match part.kind {
            Sliding => sense * rng.random_range(0.08..0.3),
            _ if rng.random_bool(0.3) => sense * rng.random_range(0.3..0.8),
            _ => sense,
        };
        let shares_last = joint > 0 && rng.random_bool(0.15);
        if joint > 0 && !shares_last {
            motor += 1;
        }
        if rng.random_bool(0.1) {
            // A motor that moves nothing comes before this one.
            motor += 1;
        }
        terms.push((motor, joint, rate));
        if rng.random_bool(0.15) {
            motor += 1;
            terms.push((motor, joint, 0.7 * rate));
        }
    }
    machine(&parts, &terms)
}

/// The angle and the place of an axis do not say everything, so a joint counts as right when
/// a true joint has its kind, its axis and its motors.
#[test]
#[ignore = "takes a few minutes"]
fn what_is_stated_as_known_is_right() {
    let (mut joints, mut known, mut wrong, mut no_answer) = (0, 0, vec![], 0);
    let (mut kinds, mut wrong_kinds) = (0, vec![]);
    for seed in 0..60 {
        let mut rng = StdRng::seed_from_u64(9000 + seed);
        let design = random_machine(&mut rng);
        let motors = design.mechanism.actuators.len();
        joints += design.mechanism.joints.len();
        let case = watch_machine(design, seed, 1, NOISE, motor_moves(seed, motors, 0.45, 24));
        let Ok(fit) = fit(&case.seen, &find_structure(&case.seen, NOISE), NOISE) else {
            no_answer += 1;
            continue;
        };
        let names: Vec<_> = (0..motors).map(|m| MotorAddress(m.to_string())).collect();
        let model = to_mechanism(&fit, &case.seen, &names);
        let design = &case.design.mechanism;
        let poses = link_poses(design, &case.start).unwrap();
        let to_camera = case.cameras[0].pose.value.inverse();
        let motors_of = |map: &mechanism::ActuationMap, joint: usize| -> Vec<(String, f64)> {
            let own = map.terms.iter().filter(|term| term.joint == JointId(joint));
            own.map(|term| (term.motor.0.clone(), term.ratio)).collect()
        };
        let mut left: Vec<usize> = (0..design.joints.len()).collect();
        for (joint, learned) in model.joints.iter().enumerate() {
            let ours = motors_of(&model.actuation, joint);
            // The kind can be known when the axis is not.
            let has_kind = (0..design.joints.len()).any(|truth| {
                let theirs = motors_of(&design.actuation, truth);
                design.joints[truth].kind.value == learned.kind.value
                    && ours
                        .iter()
                        .any(|our| theirs.iter().any(|their| our.0 == their.0))
            });
            if learned.kind.is_known() {
                kinds += 1;
                if !has_kind {
                    wrong_kinds.push((seed, joint, learned.kind.value));
                }
            }
            if !learned.axis.is_known() || !learned.kind.is_known() {
                continue;
            }
            known += 1;
            // Slides in a row on one motor cannot be seen apart from one slide that is their
            // sum.
            let is_sum_of_slides = |joint: usize, ours: &[(String, f64)]| {
                let mut way = Vector3::zeros();
                let own = |truth: &usize| motors_of(&design.actuation, *truth);
                (0..design.joints.len())
                    .filter(|t| design.joints[*t].kind.value == Sliding)
                    .filter(|t| own(t).iter().map(|m| &m.0).eq(ours.iter().map(|m| &m.0)))
                    .any(|t| {
                        way +=
                            to_camera * (poses[t + 1] * design.joints[t].axis.value * own(&t)[0].1);
                        learned.kind.value == Sliding
                            && way.angle(&fit.screws[joint].direction).to_degrees() < 5.0
                    })
            };
            let is_right = |truth: &usize| {
                let theirs = motors_of(&design.actuation, *truth);
                let axis: Vector3<f64> =
                    to_camera * (poses[truth + 1] * design.joints[*truth].axis.value);
                let axis = axis * theirs[0].1.signum();
                let same_motors = ours.iter().map(|m| &m.0).eq(theirs.iter().map(|m| &m.0));
                let turns = design.joints[*truth].kind.value == Rotating;
                let rates = ours.iter().zip(&theirs);
                let mut rates = rates.map(|(a, b)| (a.1.abs() - b.1.abs()).abs());
                design.joints[*truth].kind.value == learned.kind.value
                    && same_motors
                    && axis.angle(&fit.screws[joint].direction).to_degrees() < 5.0
                    && (!turns || rates.all(|off| off < 0.05))
            };
            match left.iter().position(is_right) {
                Some(index) => {
                    left.remove(index);
                }
                None if is_sum_of_slides(joint, &ours) => {}
                None => wrong.push((seed, joint, learned.kind.value, ours)),
            }
        }
        if wrong.last().is_some_and(|(last, ..)| *last == seed) {
            println!(
                "machine {seed}: {:.2} px, notes {:?}",
                fit.pixel_error, model.motor_notes
            );
            for (index, joint) in design.joints.iter().enumerate() {
                let axis = to_camera * (poses[index + 1] * joint.axis.value);
                let motors = motors_of(&design.actuation, index);
                let seen = case.true_links.iter().zip(&case.seen.tracks);
                let seen = seen.filter(|(l, t)| **l == index + 1 && t.pixels[0].is_some());
                println!(
                    "  true {index}: {:?} on {}, {:.2?}, {motors:.2?}, {} points",
                    joint.kind.value,
                    joint.parent.0,
                    axis.as_slice(),
                    seen.count()
                );
            }
            for index in 0..model.joints.len() {
                println!(
                    "  found {index}: {:?} on {:?}, {:.2?}, {:.2?}, apart {:.2}, {:?}",
                    fit.screws[index].kind,
                    fit.structure.parent[index].map(|p| p + 1).unwrap_or(0),
                    fit.screws[index].direction.as_slice(),
                    motors_of(&model.actuation, index),
                    fit.disagreement[index].to_degrees(),
                    fit.doubt(index)
                );
            }
        }
    }
    println!("{joints} joints, {known} known, {no_answer} machines without an answer");
    println!("wrong: {wrong:?}");
    println!("{kinds} kinds known, wrong: {wrong_kinds:?}");
    assert!(
        2 * known > joints,
        "only {known} of {joints} joints are known"
    );
    assert!(
        wrong.len() * 50 <= joints,
        "too many wrong answers are stated as known"
    );
}
