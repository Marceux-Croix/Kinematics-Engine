//! A recording of a simulated arm that one camera sees exactly, for the tests.

use estimator::{Observations, Track};
use nalgebra::Point3;
use sim::{ArmDesign, design_by_name, random_arm, see_points, surface_points, webcam};

const SIZE: [u32; 2] = [1280, 720];

/// A random arm, with each joint moved alone and then all together.
pub fn seen(seed: u64, joints: usize) -> (Observations, ArmDesign) {
    watched(random_arm(seed, joints), seed)
}

/// The same for the desktop arm, whose axes lie well apart.
pub fn desktop() -> (Observations, ArmDesign) {
    watched(design_by_name("desktop").expect("it is built in"), 1)
}

fn watched(design: ArmDesign, seed: u64) -> (Observations, ArmDesign) {
    let joints = design.mechanism.joints.len();
    let points = surface_points(&design, 30, seed);
    let eye = Point3::new(0.9, -0.5, 0.6);
    let camera = webcam("test", eye, Point3::new(0.0, 0.0, 0.25), 60.0, SIZE);
    let size = SIZE.map(f64::from);
    let start = design.start.clone();
    let mut poses = vec![start.clone()];
    for joint in 0..joints {
        for turn in [-0.45, -0.3, -0.15, 0.15, 0.3, 0.45] {
            let mut pose = start.clone();
            pose[joint] += turn;
            poses.push(pose);
        }
    }
    for n in 1..13 {
        let mixed = (0..joints).map(|j| start[j] + 0.4 * ((n * (j + 2)) as f64).sin());
        poses.push(mixed.collect());
    }
    let mut tracks = vec![Track::new(0, vec![]); points.len()];
    for pose in &poses {
        let places = see_points(&design, &camera, size, pose, &points);
        for (track, place) in tracks.iter_mut().zip(places) {
            track.pixels.push(place);
        }
    }
    let seen = Observations {
        picture_sizes: vec![size],
        motors: poses,
        tracks,
    };
    (seen, design)
}
