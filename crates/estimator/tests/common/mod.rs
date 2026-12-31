//! Watches simulated machines with exact point tracks and small noise, and compares the
//! answer with the true design. No lens data reaches the estimator.
#![allow(dead_code)]

pub mod linkage;
pub mod machine;
pub mod outside;

use estimator::{Fit, Observations, Track};
use mechanism::{CameraModel, link_poses};
use nalgebra::{Point3, Vector3};
use rand::{RngExt, SeedableRng, rngs::StdRng};
use sim::{ArmDesign, random_arm, see_points, surface_points, webcam};

pub const SIZE: [f64; 2] = [1280.0, 720.0];

pub struct Case {
    pub design: ArmDesign,
    pub cameras: Vec<CameraModel>,
    pub start: Vec<f64>,
    pub seen: Observations,
    pub true_links: Vec<usize>,
}

/// One reference pose, six small moves of each joint alone, then mixed poses.
pub fn watch(seed: u64, joints: usize, cameras: usize, noise: f64) -> Case {
    watch_design(random_arm(seed, joints), seed, cameras, noise)
}

pub fn watch_design(design: ArmDesign, seed: u64, cameras: usize, noise: f64) -> Case {
    watch_moves(design, seed, cameras, noise, usual_moves)
}

/// Moves of the joints from the start, pose by pose. The first pose is the start itself.
pub type Moves = fn(&mut StdRng, usize) -> Vec<Vec<f64>>;

fn usual_moves(rng: &mut StdRng, joints: usize) -> Vec<Vec<f64>> {
    let mut moves = vec![];
    for joint in 0..joints {
        for step in [-0.45, -0.3, -0.15, 0.15, 0.3, 0.45] {
            let mut pose = vec![0.0; joints];
            pose[joint] = step;
            moves.push(pose);
        }
    }
    moves.extend(mixed_moves(rng, joints, 30));
    moves
}

pub fn mixed_moves(rng: &mut StdRng, joints: usize, count: usize) -> Vec<Vec<f64>> {
    let mut pose = || (0..joints).map(|_| rng.random_range(-0.6..0.6)).collect();
    (0..count).map(|_| pose()).collect()
}

pub fn watch_moves(design: ArmDesign, seed: u64, cameras: usize, noise: f64, moves: Moves) -> Case {
    let joints = design.mechanism.joints.len();
    let mut rng = StdRng::seed_from_u64(seed ^ 0xABCD);
    let cameras = webcams(&mut rng, cameras);
    let start: Vec<f64> = (0..joints).map(|_| rng.random_range(-0.5..0.5)).collect();
    let mut poses = vec![start.clone()];
    for moved in moves(&mut rng, joints) {
        poses.push(start.iter().zip(moved).map(|(q, by)| q + by).collect());
    }
    let map = &design.mechanism.actuation;
    let goal = |pose: &Vec<f64>, j| map.motor_goal(mechanism::JointId(j), pose[j]).unwrap().1;
    let motors = poses
        .iter()
        .map(|pose| (0..joints).map(|j| goal(pose, j)).collect());
    let motors = motors.collect();
    film(design, seed, cameras, noise, &mut rng, poses, motors)
}

pub fn webcams(rng: &mut StdRng, count: usize) -> Vec<CameraModel> {
    let view = rng.random_range(45.0..75.0);
    let size = SIZE.map(|side| side as u32);
    [Point3::new(0.9, -0.5, 0.6), Point3::new(-0.3, -1.0, 0.45)]
        .into_iter()
        .take(count)
        .map(|eye| webcam("test", eye, Point3::new(0.0, 0.0, 0.25), view, size))
        .collect()
}

/// What the cameras see of the machine when its joints stand at `poses`, while its motors
/// report `motors`.
pub fn film(
    design: ArmDesign,
    seed: u64,
    cameras: Vec<CameraModel>,
    noise: f64,
    rng: &mut StdRng,
    poses: Vec<Vec<f64>>,
    motors: Vec<Vec<f64>>,
) -> Case {
    film_points(design, seed, cameras, noise, rng, poses, motors, 24)
}

/// The same with a given number of points on each link.
#[allow(clippy::too_many_arguments)]
pub fn film_points(
    design: ArmDesign,
    seed: u64,
    cameras: Vec<CameraModel>,
    noise: f64,
    rng: &mut StdRng,
    poses: Vec<Vec<f64>>,
    motors: Vec<Vec<f64>>,
    per_link: usize,
) -> Case {
    let points = surface_points(&design, per_link, seed);
    let mut tracks = vec![];
    let mut true_links = vec![];
    for (camera, model) in cameras.iter().enumerate() {
        let pictures: Vec<_> = poses
            .iter()
            .map(|pose| see_points(&design, model, SIZE, pose, &points))
            .collect();
        for (index, point) in points.iter().enumerate() {
            let mut blur = || noise * gaussian(rng);
            let pixels = pictures
                .iter()
                .map(|picture| picture[index].map(|[x, y]| [x + blur(), y + blur()]));
            tracks.push(Track::new(camera, pixels.collect()));
            true_links.push(point.link);
        }
    }
    Case {
        seen: Observations {
            picture_sizes: vec![SIZE; cameras.len()],
            motors,
            tracks,
        },
        start: poses[0].clone(),
        design,
        cameras,
        true_links,
    }
}

pub fn gaussian(rng: &mut StdRng) -> f64 {
    let (a, b): (f64, f64) = (rng.random_range(1e-12..1.0), rng.random_range(0.0..1.0));
    (-2.0 * a.ln()).sqrt() * (std::f64::consts::TAU * b).cos()
}

/// The learned joint of a motor, when the fit could solve it.
pub fn solved_joint(fit: &Fit, motor: usize) -> Option<usize> {
    fit.structure
        .joint_of(motor)
        .filter(|&joint| fit.solved[joint])
}

/// Why the motion of a joint leaves it in doubt. The thin arms of these tests can also be too small
/// in the picture, which says nothing about how well the motion is explained.
pub fn doubt_of_motion(fit: &Fit, joint: usize) -> Option<&'static str> {
    fit.doubt(joint)
        .filter(|reason| !reason.contains("too small or too plain in the picture"))
}

/// Angle in degrees between each learned and true axis, in the camera's frame.
/// A joint that the fit marks as unknown is left out.
pub fn axis_errors(case: &Case, fit: &Fit) -> Vec<f64> {
    let mechanism = &case.design.mechanism;
    let poses = link_poses(mechanism, &case.start).unwrap();
    let to_camera = case.cameras[0].pose.value.inverse();
    (0..mechanism.joints.len())
        .filter_map(|joint| {
            let mut terms = mechanism.actuation.terms.iter();
            let term = terms.find(|term| term.joint.0 == joint)?;
            let mut motors = mechanism.actuators.iter();
            let motor = motors.position(|motor| motor.address == term.motor)?;
            let learned = &fit.screws[solved_joint(fit, motor)?];
            let axis = mechanism.joints[joint].axis.value * term.ratio.signum();
            let truth: Vector3<f64> = to_camera * (poses[joint + 1] * axis);
            Some(truth.angle(&learned.direction).to_degrees())
        })
        .collect()
}

pub fn median(mut values: Vec<f64>) -> f64 {
    values.sort_by(f64::total_cmp);
    values[values.len() / 2]
}
