//! A machine that was learned from few pictures in which the points slipped, so that its axes
//! have the errors of a poor learning run.

use crate::common::{Case, film_points, solved_joint};
use estimator::{Fit, Observations, examine, find_structure, fit};
use nalgebra::Point3;
use rand::{RngExt, SeedableRng, rngs::StdRng};
use sim::{ArmDesign, Clock, Facet, Mesh, SimWorld, design_by_name, webcam_around};
use std::sync::Arc;

/// The usual error of a followed point, in pixels.
pub const NOISE: f64 = 0.5;
/// All points of one part slip together by up to this many pixels.
const SLIP: f64 = 1.0;
/// Points on each part.
const POINTS: usize = 24;
const PICTURE: [u32; 2] = [1280, 720];

pub struct Lesson {
    pub case: Case,
    pub fit: Fit,
    pub seed: u64,
}

impl Lesson {
    /// Films few and small moves of the named machine with one webcam, and learns it from them.
    /// `None` when the pictures do not lead to a machine with every joint in its place.
    pub fn new(name: &str, seed: u64) -> Option<Self> {
        let design = design(name);
        let joints = design.start.len();
        let mut rng = StdRng::seed_from_u64(seed ^ 0xABCD);
        let world = SimWorld::new(design.clone(), Clock::manual());
        let direction = rng.random_range(20.0..70.0);
        let camera = webcam_around(&world, [direction, 25.0, 2.0], 55.0, PICTURE);
        let mut poses = vec![design.start.clone()];
        let turned = |by: Vec<f64>| design.start.iter().zip(by).map(|(q, by)| q + by).collect();
        for joint in 0..joints {
            for step in [-0.25, -0.12, 0.12, 0.25] {
                let mut by = vec![0.0; joints];
                by[joint] = step;
                poses.push(turned(by));
            }
        }
        for _ in 0..8 {
            let by = (0..joints).map(|_| rng.random_range(-0.25..0.25));
            poses.push(turned(by.collect()));
        }
        let cameras = vec![camera];
        let motors = poses.clone();
        let mut case = film_points(
            design, seed, cameras, NOISE, &mut rng, poses, motors, POINTS,
        );
        slip(&mut case.seen, &case.true_links, seed, 0);
        let fit = fit(&case.seen, &find_structure(&case.seen, NOISE), NOISE).ok()?;
        let parents = (0..joints).map(|joint| joint.checked_sub(1));
        let in_order = (0..joints).all(|motor| solved_joint(&fit, motor) == Some(motor))
            && fit.structure.parent == parents.collect::<Vec<_>>();
        let fit = examine(&fit, &case.seen, NOISE);
        in_order.then_some(Self { case, fit, seed })
    }

    #[allow(dead_code)] // Only one of the examples adds pictures.
    /// Adds the picture that the camera takes at each of these motor positions.
    pub fn film(&self, seen: &mut Observations, motors: &[Vec<f64>]) {
        let first = seen.motors.len();
        let mut rng = StdRng::seed_from_u64(self.seed ^ 0xF11 ^ ((first as u64) << 16));
        let mut more = film_points(
            self.case.design.clone(),
            self.seed,
            self.case.cameras.clone(),
            NOISE,
            &mut rng,
            motors.to_vec(),
            motors.to_vec(),
            POINTS,
        )
        .seen;
        seen.motors.append(&mut more.motors);
        for (track, new) in seen.tracks.iter_mut().zip(&mut more.tracks) {
            track.pixels.append(&mut new.pixels);
        }
        slip(seen, &self.case.true_links, self.seed, first);
    }
}

/// Returns the machine of this name. With `+tool` at the end it holds a pointed tool of 12 cm along
/// the axis of its last joint.
fn design(name: &str) -> ArmDesign {
    let bare = name.trim_end_matches("+tool");
    let mut design = design_by_name(bare).expect("the machine has a design");
    if bare != name {
        const LENGTH: f64 = 0.12;
        const RADIUS: f64 = 0.02;
        let last = design.mechanism.links.len() - 1;
        let end = Point3::new(0.0, 0.0, LENGTH);
        design.mechanism.links[last].shape = vec![(Point3::origin(), end, RADIUS)];
        let mesh = design.mesh.as_mut().expect("the machine has a true shape");
        let mut links = mesh.0.to_vec();
        let around = |part: u8| {
            let (sin, cos) = (f64::from(part) * std::f64::consts::TAU / 12.0).sin_cos();
            Point3::new(RADIUS * cos, RADIUS * sin, 0.0)
        };
        links[last].extend((0..12).map(|part| Facet {
            corners: [around(part), around(part + 1), end].map(|corner| corner.cast()),
            normals: [around(part).coords.normalize().cast(); 3],
            color: [0.2; 3],
        }));
        design.mesh = Some(Mesh(Arc::new(links)));
    }
    design
}

/// Shifts all points of each part together, in a way that depends smoothly on its joint, as on a
/// surface along which the tracker slips. Only the pictures from number `first` on change.
fn slip(seen: &mut Observations, links: &[usize], seed: u64, first: usize) {
    let mut rng = StdRng::seed_from_u64(seed ^ 0x511F);
    let start = seen.motors[0].clone();
    for link in 1..=start.len() {
        let angle: f64 = rng.random_range(0.0..std::f64::consts::TAU);
        let own = seen.tracks.iter_mut().zip(links);
        for (track, _) in own.filter(|(_, on)| **on == link) {
            for (pose, pixel) in track.pixels.iter_mut().enumerate().skip(first) {
                let turn = seen.motors[pose][link - 1] - start[link - 1];
                if let Some([x, y]) = pixel {
                    let by = SLIP * (turn / 0.15).tanh();
                    (*x, *y) = (*x + by * angle.cos(), *y + by * angle.sin());
                }
            }
        }
    }
}
