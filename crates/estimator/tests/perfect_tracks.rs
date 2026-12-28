//! Learns random arms from exact point tracks with small noise, and compares the
//! answer with the arm's true design. No lens data reaches the estimator.

use estimator::{Fit, Observations, Track, best_next, find_structure, fit, refine, to_mechanism};
use mechanism::{CameraModel, link_poses};
use nalgebra::{Point3, Vector3};
use rand::{RngExt, SeedableRng, rngs::StdRng};
use sim::{ArmDesign, random_arm, random_geared_arm, see_points, surface_points, webcam};

const SIZE: [f64; 2] = [1280.0, 720.0];

struct Case {
    design: ArmDesign,
    cameras: Vec<CameraModel>,
    start: Vec<f64>,
    seen: Observations,
    true_links: Vec<usize>,
}

/// One reference pose, six small moves of each joint alone, then mixed poses.
fn watch(seed: u64, joints: usize, cameras: usize, noise: f64) -> Case {
    watch_design(random_arm(seed, joints), seed, cameras, noise)
}

fn watch_design(design: ArmDesign, seed: u64, cameras: usize, noise: f64) -> Case {
    let joints = design.mechanism.joints.len();
    let mut rng = StdRng::seed_from_u64(seed ^ 0xABCD);
    let view = rng.random_range(45.0..75.0);
    let size = SIZE.map(|side| side as u32);
    let cameras: Vec<_> = [Point3::new(0.9, -0.5, 0.6), Point3::new(-0.3, -1.0, 0.45)]
        .into_iter()
        .take(cameras)
        .map(|eye| webcam("test", eye, Point3::new(0.0, 0.0, 0.25), view, size))
        .collect();
    let start: Vec<f64> = (0..joints).map(|_| rng.random_range(-0.5..0.5)).collect();
    let mut poses = vec![start.clone()];
    for joint in 0..joints {
        for step in [-0.45, -0.3, -0.15, 0.15, 0.3, 0.45] {
            let mut pose = start.clone();
            pose[joint] += step;
            poses.push(pose);
        }
    }
    for _ in 0..30 {
        poses.push(
            start
                .iter()
                .map(|q| q + rng.random_range(-0.6..0.6))
                .collect(),
        );
    }

    let points = surface_points(&design, 24, seed);
    let mut tracks = vec![];
    let mut true_links = vec![];
    for (camera, model) in cameras.iter().enumerate() {
        let pictures: Vec<_> = poses
            .iter()
            .map(|pose| see_points(&design, model, SIZE, pose, &points))
            .collect();
        for (index, point) in points.iter().enumerate() {
            let mut blur = || noise * gaussian(&mut rng);
            let pixels = pictures
                .iter()
                .map(|picture| picture[index].map(|[x, y]| [x + blur(), y + blur()]));
            tracks.push(Track {
                camera,
                pixels: pixels.collect(),
            });
            true_links.push(point.link);
        }
    }
    let map = &design.mechanism.actuation;
    let motors = poses.iter().map(|pose| {
        (0..joints)
            .map(|j| map.motor_goal(mechanism::JointId(j), pose[j]).unwrap().1)
            .collect()
    });
    let seen = Observations {
        picture_sizes: vec![SIZE; cameras.len()],
        motors: motors.collect(),
        tracks,
    };
    Case {
        design,
        cameras,
        start,
        seen,
        true_links,
    }
}

fn gaussian(rng: &mut StdRng) -> f64 {
    let (a, b): (f64, f64) = (rng.random_range(1e-12..1.0), rng.random_range(0.0..1.0));
    (-2.0 * a.ln()).sqrt() * (std::f64::consts::TAU * b).cos()
}

/// Angle in degrees between each learned and true axis, in the camera's frame.
/// A joint that the fit marks as unknown is left out.
fn axis_errors(case: &Case, fit: &Fit) -> Vec<f64> {
    let mechanism = &case.design.mechanism;
    let poses = link_poses(mechanism, &case.start).unwrap();
    let to_camera = case.cameras[0].pose.value.inverse();
    (0..mechanism.joints.len())
        .filter(|&joint| fit.solved[joint])
        .map(|joint| {
            let sign = mechanism.actuation.terms[joint].ratio.signum();
            let truth: Vector3<f64> =
                to_camera * (poses[joint + 1] * (mechanism.joints[joint].axis.value * sign));
            truth.angle(&fit.screws[joint].direction).to_degrees()
        })
        .collect()
}

fn median(mut values: Vec<f64>) -> f64 {
    values.sort_by(f64::total_cmp);
    values[values.len() / 2]
}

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
        let found: Vec<_> = (0..joints).filter(|&m| fit.solved[m]).collect();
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
                    .filter(|l| **l == Some(motor))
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
            println!(
                "  joint {}: {error:.2} deg, rival {:?}",
                motor + 1,
                fit.rivals[motor]
            );
            assert!(
                error < 3.0 || fit.doubt(motor).is_some(),
                "arm {seed}: joint {} is wrong but reported as certain",
                motor + 1
            );
            assert_eq!(
                fit.structure.parent[motor],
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
        for motor in (0..5).filter(|&motor| fit.doubt(motor).is_none()) {
            let error = fit.ratios[motor] / truth[motor] - 1.0;
            println!(
                "arm {seed} joint {}: true ratio {:.3}, error {:.2}%",
                motor + 1,
                truth[motor],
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
    assert!(fit.solved.iter().all(|solved| *solved), "{:?}", fit.solved);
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

/// A survey of arms that were not used to write the estimator. Run it with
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
        let solved: Vec<_> = (0..joints).filter(|&m| fit.solved[m]).collect();
        for (&motor, error) in solved.iter().zip(axis_errors(&case, &fit)) {
            let axis = &learned[motor].axis;
            let ordered = fit.structure.parent[motor] == motor.checked_sub(1);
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
