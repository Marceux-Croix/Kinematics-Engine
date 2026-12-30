//! Measures a simulated machine without a camera: with a ruler, and by touching things.

use super::{Case, gaussian, solved_joint};
use estimator::{Fit, MeasuredLength, TouchedMark, TouchedSurface};
use mechanism::{JointId, link_poses};
use nalgebra::{DMatrix, DVector, Isometry3, Matrix3, Point3, Vector3};
use rand::{RngExt, SeedableRng, rngs::StdRng};
use sim::surface_points;

/// Millimeters for each unit of the simulated machines.
pub const MILLIMETERS: f64 = 1000.0;

/// The place and direction of a true axis at the start, in the frame of the first camera.
pub fn true_axis(case: &Case, joint: usize) -> (Point3<f64>, Vector3<f64>) {
    let mechanism = &case.design.mechanism;
    let poses = link_poses(mechanism, &case.start).unwrap();
    let to_camera = case.cameras[0].pose.value.inverse();
    let pose = to_camera * poses[joint + 1];
    let axis = pose * mechanism.joints[joint].axis.value;
    (pose.translation.vector.into(), axis)
}

/// The true distance between two axes in millimeters: square to them when they are parallel, and
/// between their nearest places otherwise.
pub fn true_distance(case: &Case, joints: [usize; 2]) -> f64 {
    let [(from, one), (to, other)] = joints.map(|joint| true_axis(case, joint));
    let (between, across) = (to - from, one.cross(&other));
    MILLIMETERS
        * match across.norm() < 0.1 {
            true => (between - one * between.dot(&one)).norm(),
            false => between.dot(&across.normalize()).abs(),
        }
}

/// A distance as read from a ruler with a random error of the given size.
pub fn ruler(case: &Case, joints: [usize; 2], error: f64, rng: &mut StdRng) -> MeasuredLength {
    MeasuredLength {
        joints,
        millimeters: true_distance(case, joints) + error * gaussian(rng),
        error,
    }
}

/// Pairs of neighboring joints whose axes are at least 30 mm apart.
pub fn long_pairs(case: &Case) -> Vec<[usize; 2]> {
    let joints = case.design.mechanism.joints.len();
    let pairs = (1..joints).map(|joint| [joint - 1, joint]);
    pairs
        .filter(|pair| true_distance(case, *pair) > 30.0)
        .collect()
}

/// A spot at the tip touches one mark with random joint positions. `error` is the usual distance
/// between them at a touch, in millimeters.
pub fn touch_mark(case: &Case, count: usize, error: f64, seed: u64) -> TouchedMark {
    let mut rng = StdRng::seed_from_u64(seed ^ 0x70C4);
    let start = near_start(case, &mut rng, 0.3);
    let mark = tip(case, &start);
    let touch = |_| {
        // The error has three directions.
        let miss = Vector3::from_fn(|_, _| gaussian(&mut rng)) * error / 3.0_f64.sqrt();
        reach(
            case,
            mark + miss / MILLIMETERS,
            Matrix3::identity(),
            &mut rng,
        )
    };
    TouchedMark {
        link: case.start.len() - 1,
        touches: (0..count).map(touch).collect(),
        error,
    }
}

/// A spot at the tip touches a level table at random places. `heights` holds for each contact
/// how far above the table (in millimeters) the thing is that the arm really touches.
pub fn touch_table(case: &Case, heights: &[f64], error: f64, seed: u64) -> TouchedSurface {
    let mut rng = StdRng::seed_from_u64(seed ^ 0x7AB1E);
    let up = Vector3::z();
    let touch = |height: &f64| {
        let height = 150.0 + height + error * gaussian(&mut rng);
        let goal = Point3::from(up * height / MILLIMETERS);
        reach(case, goal, up * up.transpose(), &mut rng)
    };
    TouchedSurface {
        link: case.start.len() - 1,
        touches: heights.iter().map(touch).collect(),
        error,
    }
}

/// The place of a spot at the end of the last link, a little beside its middle.
fn tip(case: &Case, pose: &[f64]) -> Point3<f64> {
    let mechanism = &case.design.mechanism;
    let joints = mechanism.joints.len();
    let length = mechanism.links[joints].shape[0].1.z;
    link_poses(mechanism, pose).unwrap()[joints] * Point3::new(0.01, 0.0, length)
}

fn near_start(case: &Case, rng: &mut StdRng, reach: f64) -> Vec<f64> {
    let turns = case.start.iter();
    turns.map(|q| q + rng.random_range(-reach..reach)).collect()
}

/// Returns random motor positions in which the spot is at `goal`. Only differences that `counts`
/// keeps matter.
fn reach(case: &Case, goal: Point3<f64>, counts: Matrix3<f64>, rng: &mut StdRng) -> Vec<f64> {
    let joints = case.start.len();
    loop {
        let mut pose = near_start(case, rng, 0.8);
        for _ in 0..80 {
            let here = tip(case, &pose);
            let effect = DMatrix::from_fn(3, joints, |row, joint| {
                let mut moved = pose.clone();
                moved[joint] += 1e-6;
                (counts * (tip(case, &moved) - here) / 1e-6)[row]
            });
            let away = DVector::from_column_slice((counts * (goal - here)).as_slice());
            let square = &effect * effect.transpose() + DMatrix::identity(3, 3) * 1e-8;
            let change = effect.transpose() * square.cholesky().unwrap().solve(&away);
            let share = (0.3 / change.amax().max(1e-12)).min(1.0);
            for (q, change) in pose.iter_mut().zip(change.iter()) {
                *q += share * change;
            }
        }
        let mut turned = pose
            .iter()
            .zip(&case.start)
            .map(|(q, from)| (q - from).abs());
        let miss = counts * (goal - tip(case, &pose));
        if turned.all(|turn| turn < 1.6) && miss.norm() < 1e-6 {
            let map = &case.design.mechanism.actuation;
            let motor = |joint: usize| map.motor_goal(JointId(joint), pose[joint]).unwrap().1;
            return (0..joints).map(motor).collect();
        }
    }
}

/// The true scale of a fit in millimeters for each unit, from the distance between the camera and
/// the axis of the second joint.
pub fn true_scale(case: &Case, fit: &Fit) -> f64 {
    let (place, axis) = true_axis(case, 1);
    let away = |place: Vector3<f64>, axis: Vector3<f64>| (place - axis * place.dot(&axis)).norm();
    let learned = &fit.screws[solved_joint(fit, 1).expect("the joint is solved")];
    let told = away(learned.through.coords, learned.direction.into_inner());
    MILLIMETERS * away(place.coords, axis) / told
}

/// The usual error in millimeters with which the fit moves the points of the last link to new
/// positions of the machine. The fit gets its best scale, so only errors of the shape count. `seed` is the one with which the case was filmed.
pub fn tip_error(case: &Case, seed: u64, fit: &Fit) -> f64 {
    let mechanism = &case.design.mechanism;
    let joints = mechanism.joints.len();
    let mut rng = StdRng::seed_from_u64(77);
    let to_camera = case.cameras[0].pose.value.inverse();
    let per_link = case
        .true_links
        .iter()
        .filter(|link| **link == joints)
        .count();
    let all = surface_points(&case.design, per_link / case.cameras.len(), seed);
    let start = link_poses(mechanism, &case.start).unwrap()[joints];
    let mut moves = vec![];
    for _ in 0..30 {
        let moved: Vec<f64> = (0..joints).map(|_| rng.random_range(-0.8..0.8)).collect();
        let pose: Vec<f64> = case
            .start
            .iter()
            .zip(&moved)
            .map(|(q, by)| q + by)
            .collect();
        let end = link_poses(mechanism, &pose).unwrap()[joints];
        let map = &mechanism.actuation;
        let motor = |j: usize, at: &[f64]| map.motor_goal(JointId(j), at[j]).unwrap().1;
        let learned = (0..joints).fold(Isometry3::identity(), |total, j| {
            let joint = solved_joint(fit, j).expect("all joints are solved");
            let turn = motor(j, &pose) - motor(j, &case.start);
            total * fit.screws[joint].motion(fit.ratios[joint] * turn)
        });
        for (track, point) in all.iter().enumerate().filter(|(_, p)| p.link == joints) {
            let Some(place) = fit.points[track] else {
                continue;
            };
            let truth = to_camera.rotation * (end * point.place - start * point.place);
            moves.push((learned * place - place, truth * MILLIMETERS));
        }
    }
    let along: f64 = moves.iter().map(|(told, truth)| told.dot(truth)).sum();
    let square: f64 = moves.iter().map(|(told, _)| told.norm_squared()).sum();
    let misses = moves
        .iter()
        .map(|(told, truth)| told * (along / square) - truth);
    (misses.map(|miss| miss.norm_squared()).sum::<f64>() / moves.len() as f64).sqrt()
}
