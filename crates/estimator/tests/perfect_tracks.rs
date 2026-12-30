//! Learns random arms from exact point tracks with small noise, and compares the
//! answer with the arm's true design. No lens data reaches the estimator.

mod common;

use common::*;
use estimator::{best_for_motor, best_next, find_structure, fit, refine, to_mechanism};
use sim::random_geared_arm;

#[test]
fn structure_matches_the_true_arm() {
    for seed in 0..3 {
        let case = watch(seed, 5, 1, 0.3);
        let fit = fit(&case.seen, &find_structure(&case.seen, 0.3), 0.3).unwrap();
        let structure = &fit.structure;
        let expected: Vec<_> = (0..5usize).map(|motor| motor.checked_sub(1)).collect();
        assert_eq!(structure.parent, expected, "arm {seed}");
        let placed = structure.link_of_track.iter().zip(&case.true_links);
        let placed: Vec<_> = placed
            .filter_map(|(link, t)| Some((link.as_ref()? + 1, *t)))
            .collect();
        let right = placed
            .iter()
            .filter(|(found, truth)| found == truth)
            .count();
        assert!(
            right as f64 > 0.95 * placed.len() as f64,
            "arm {seed}: {right} of {}",
            placed.len()
        );
    }
}

#[test]
fn axes_are_found_with_no_lens_data() {
    let mut all = vec![];
    for seed in 0..6 {
        let case = watch(seed, 5, 1, 0.3);
        let fit = fit(&case.seen, &find_structure(&case.seen, 0.3), 0.3).unwrap();
        let errors = axis_errors(&case, &fit);
        let names: Vec<_> = (0..5)
            .map(|i| mechanism::MotorAddress(i.to_string()))
            .collect();
        let joints = to_mechanism(&fit, &case.seen, &names).joints;
        let expected = joints
            .iter()
            .filter_map(|j| Some(j.axis.deviation?.to_degrees()));
        println!(
            "arm {seed}: expected {:.2?} deg",
            expected.collect::<Vec<_>>()
        );
        let focal = fit.lenses[0].focal / case.cameras[0].lens.value.focal;
        println!(
            "arm {seed}: axes {errors:.2?} deg, focal x{focal:.3}, {:.2} px",
            fit.pixel_error
        );
        all.extend(errors);
    }
    let median = median(all);
    println!("median {median:.3} deg");
    assert!(median < 0.5);
}

/// These arms have joints that spin their own link, so point movement alone gives
/// the wrong order for them.
#[test]
fn joint_order_is_right_for_hard_arms() {
    for seed in [3, 7, 10, 15, 22, 34, 37, 39] {
        let joints = 3 + seed as usize % 4;
        let case = watch(seed, joints, 1, 0.3);
        let fit = fit(&case.seen, &find_structure(&case.seen, 0.3), 0.3).unwrap();
        let found: Vec<_> = (0..joints)
            .filter(|&m| solved_joint(&fit, m).is_some())
            .collect();
        println!(
            "arm {seed}: {:?}, {} of {joints} solved, {:.2} px, {:.2?}",
            fit.structure.parent,
            found.len(),
            fit.pixel_error,
            axis_errors(&case, &fit)
        );
        for motor in (0..joints).filter(|motor| !found.contains(motor)) {
            let visible = case.seen.tracks.iter().zip(&case.true_links);
            let visible = visible.filter(|(t, link)| **link > motor && t.pixels[0].is_some());
            let (visible, moved) = (
                visible.count(),
                fit.structure
                    .link_of_track
                    .iter()
                    .filter(|l| l.is_some() && **l == fit.structure.joint_of(motor))
                    .count(),
            );
            println!(
                "  joint {} is unknown: {visible} points visible beyond it, {moved} seen to move",
                motor + 1
            );
            assert!(
                visible < 8,
                "arm {seed}: joint {} could be solved",
                motor + 1
            );
        }
        for (index, &motor) in found.iter().enumerate() {
            let error = axis_errors(&case, &fit)[index];
            let joint = solved_joint(&fit, motor).unwrap();
            println!(
                "  joint {}: {error:.2} deg, rival {:?}",
                motor + 1,
                fit.rivals[joint]
            );
            assert!(
                error < 3.0 || fit.doubt(joint).is_some(),
                "arm {seed}: joint {} is wrong but reported as certain",
                motor + 1
            );
            assert_eq!(
                fit.structure.carriers_of_motors()[motor],
                motor.checked_sub(1),
                "arm {seed}"
            );
        }
    }
}

#[test]
fn gear_ratios_are_learned() {
    let (mut worst, mut known) = (0.0_f64, 0);
    for seed in 0..6 {
        let design = random_geared_arm(seed, 5);
        let truth: Vec<f64> = design
            .mechanism
            .actuation
            .terms
            .iter()
            .map(|t| t.ratio.abs())
            .collect();
        let case = watch_design(design, seed, 1, 0.3);
        let fit = fit(&case.seen, &find_structure(&case.seen, 0.3), 0.3).unwrap();
        for (motor, truth) in truth.iter().enumerate() {
            let joint = solved_joint(&fit, motor).filter(|&joint| fit.doubt(joint).is_none());
            let Some(joint) = joint else { continue };
            let error = fit.ratios[joint] / truth - 1.0;
            println!(
                "arm {seed} joint {}: true ratio {:.3}, error {:.2}%",
                motor + 1,
                truth,
                100.0 * error
            );
            worst = worst.max(error.abs());
            known += 1;
        }
        println!("  axes {:.2?}", axis_errors(&case, &fit));
    }
    assert!(known >= 25, "only {known} of 30 joints are known");
    assert!(worst < 0.03, "worst ratio error {worst:.3}");
}

/// The tracker can take a whole link for something else in a few pictures.
#[test]
fn a_few_wrong_pictures_do_not_cost_a_joint() {
    let mut case = watch(1, 5, 1, 0.3);
    let last = case.true_links.iter().map(|link| *link == 5);
    for (track, _) in case.seen.tracks.iter_mut().zip(last).filter(|(_, on)| *on) {
        for pose in [32, 41, 50] {
            if let Some(pixel) = &mut track.pixels[pose] {
                pixel[0] += 95.0;
            }
        }
    }
    let fit = fit(&case.seen, &find_structure(&case.seen, 0.3), 0.3).unwrap();
    assert!((0..5).all(|motor| solved_joint(&fit, motor).is_some()));
    let errors = axis_errors(&case, &fit);
    assert!(errors.iter().all(|error| *error < 1.5), "{errors:.2?}");
}

#[test]
fn a_second_camera_helps() {
    let error = |cameras| {
        let errors = (0..4).flat_map(|seed| {
            let case = watch(seed, 5, cameras, 0.5);
            let fit = fit(&case.seen, &find_structure(&case.seen, 0.5), 0.5).unwrap();
            axis_errors(&case, &fit)
        });
        median(errors.collect())
    };
    let (one, two) = (error(1), error(2));
    println!("one camera {one:.3} deg, two cameras {two:.3} deg");
    assert!(two < one);
}

/// The first camera saw only two of the joints move, for example because it was
/// bumped and then counts as a new camera.
#[test]
fn a_first_camera_that_saw_little_does_not_spoil_the_answer() {
    for seed in 0..4 {
        let mut case = watch(seed, 5, 2, 0.5);
        for track in case.seen.tracks.iter_mut().filter(|t| t.camera == 0) {
            track.pixels[13..].fill(None);
        }
        let fit = fit(&case.seen, &find_structure(&case.seen, 0.5), 0.5).unwrap();
        let errors = axis_errors(&case, &fit);
        println!("arm {seed}: {errors:.2?} deg");
        assert!(errors.len() >= 4 && median(errors) < 0.5);
    }
}

#[test]
fn a_camera_that_saw_nothing_has_no_known_place() {
    let mut case = watch(1, 4, 2, 0.5);
    for track in case.seen.tracks.iter_mut().filter(|t| t.camera == 1) {
        track.pixels.fill(None);
    }
    let fit = fit(&case.seen, &find_structure(&case.seen, 0.5), 0.5).unwrap();
    let names: Vec<_> = (0..4)
        .map(|i| mechanism::MotorAddress(i.to_string()))
        .collect();
    let cameras = to_mechanism(&fit, &case.seen, &names).cameras;
    assert!(cameras[0].pose.is_known());
    assert!(!cameras[1].pose.is_known() && cameras[1].pose.reason.is_some());
}

/// The pose that promises the most must really help more than the one that promises
/// the least.
#[test]
fn a_promising_pose_teaches_more() {
    let (mut chosen, mut others) = (0.0, 0.0);
    for seed in 0..6 {
        let case = watch(seed, 5, 1, 0.5);
        // Six mixed poses are known, and the other 24 are candidates.
        let known = case.seen.motors.len() - 24;
        let short = |extra: Option<usize>| {
            let mut seen = case.seen.clone();
            let keep = |pose: usize| pose < known || Some(pose) == extra;
            let mut index = 0..;
            seen.motors.retain(|_| keep(index.next().unwrap()));
            for track in &mut seen.tracks {
                let mut index = 0..;
                track.pixels.retain(|_| keep(index.next().unwrap()));
            }
            seen
        };
        let seen = short(None);
        let fit = fit(&seen, &find_structure(&seen, 0.5), 0.5).unwrap();
        let candidates = &case.seen.motors[known..];
        let best = best_next(&fit, &seen, 0.5, candidates).unwrap();
        println!("arm {seed}: {best:?}");
        let after = |pose: usize| {
            let more = short(Some(known + pose));
            let nothing = [candidates[0].clone()];
            best_next(&refine(&fit, &more, 0.5), &more, 0.5, &nothing)
                .unwrap()
                .error
        };
        chosen += after(best.index);
        others += (0..24).step_by(4).map(after).sum::<f64>() / 6.0;
        assert!(best.gain > 0.0 && best.gain < 1.0);
    }
    println!("expected tip error: chosen {chosen:.5}, others {others:.5}");
    assert!(chosen < others);
}

/// A turn of the joint itself shows its axis, and the start pose shows nothing new.
#[test]
fn a_joint_is_shown_best_by_a_pose_in_which_it_turns() {
    for seed in 0..3 {
        let case = watch(seed, 5, 1, 0.5);
        let fit = fit(&case.seen, &find_structure(&case.seen, 0.5), 0.5).unwrap();
        let start = case.seen.motors[0].clone();
        for motor in 0..start.len() {
            let mut turned = start.clone();
            turned[motor] += 0.6;
            let candidates = [start.clone(), turned, start.clone()];
            let best = best_for_motor(&fit, &case.seen, 0.5, motor, &candidates);
            assert_eq!(best, Some(1), "arm {seed}, motor {motor}");
        }
        assert_eq!(best_for_motor(&fit, &case.seen, 0.5, 0, &[]), None);
    }
}

/// A survey of more random arms. Run it with
/// `cargo test -p estimator --test perfect_tracks survey -- --ignored --nocapture`.
#[test]
#[ignore = "takes about a minute"]
fn survey_of_unseen_arms() {
    let mut errors = vec![];
    let (mut joints_seen, mut unknown, mut overconfident) = (0, 0, vec![]);
    for seed in 100..140 {
        let joints = 3 + seed as usize % 4;
        let case = watch(seed, joints, 1, 0.3);
        joints_seen += joints;
        let Ok(fit) = fit(&case.seen, &find_structure(&case.seen, 0.3), 0.3) else {
            println!("arm {seed}: no answer");
            unknown += joints;
            continue;
        };
        let names: Vec<_> = (0..joints)
            .map(|i| mechanism::MotorAddress(i.to_string()))
            .collect();
        let learned = to_mechanism(&fit, &case.seen, &names).joints;
        let solved: Vec<_> = (0..joints)
            .filter(|&m| solved_joint(&fit, m).is_some())
            .collect();
        for (&motor, error) in solved.iter().zip(axis_errors(&case, &fit)) {
            let axis = &learned[solved_joint(&fit, motor).unwrap()].axis;
            let ordered = fit.structure.carriers_of_motors()[motor] == motor.checked_sub(1);
            match axis.deviation.filter(|_| axis.is_known()) {
                Some(deviation) => {
                    let expected = deviation.to_degrees();
                    errors.push(error);
                    if error > 5.0 * expected.max(0.05) || !ordered {
                        overconfident.push((
                            seed,
                            motor + 1,
                            error,
                            expected,
                            ordered,
                            fit.pixel_error,
                        ));
                    }
                }
                None => unknown += 1,
            }
        }
        unknown += joints - solved.len();
    }
    errors.sort_by(f64::total_cmp);
    let at = |share: f64| errors[((errors.len() - 1) as f64 * share) as usize];
    println!(
        "{joints_seen} joints, {unknown} unknown, {} reported",
        errors.len()
    );
    println!(
        "axis error: middle {:.3}, 90% {:.3}, worst {:.2} deg",
        at(0.5),
        at(0.9),
        at(1.0)
    );
    for (seed, joint, error, expected, ordered, pixels) in &overconfident {
        println!(
            "overconfident: arm {seed} joint {joint}: {error:.2} deg, expected {expected:.2}, right order {ordered}, {pixels:.2} px"
        );
    }
    assert!(at(0.5) < 0.5);
    assert!(
        overconfident.len() * 50 <= joints_seen,
        "too many joints are wrong but reported as certain"
    );
}
