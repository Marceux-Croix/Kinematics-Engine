//! Takes pictures of a simulated arm in many positions.

use body::Album;
use device::Camera;
use mechanism::{CameraModel, JointId, link_poses};
use rand::{RngExt, SeedableRng, rngs::StdRng};
use sim::{
    ArmDesign, Clock, Hit, Scene, SimCamera, SimWorld, WebcamFaults, design_by_name, webcam_around,
};
use vision::average;

/// One simulated run.
#[derive(Clone, Debug)]
pub struct Case {
    pub arm: String,
    pub scene: String,
    /// One or two webcams.
    pub cameras: usize,
    /// Width of the pictures in pixels. The height is 9/16 of it.
    pub width: u32,
    pub positions: usize,
    /// How far the axes of the last joints are off, in degrees.
    pub tilt: f64,
    pub seed: u64,
}

/// Direction, height (degrees) and distance (lengths of the arm) of the webcams.
const PLACES: [[f64; 3]; 2] = [[30.0, 25.0, 2.0], [110.0, 30.0, 2.0]];
const VIEW: f64 = 55.0;
/// Farthest move of each joint from its start, in radians.
const SWING: f64 = 1.0;

/// The arm, its cameras and the positions it takes.
pub struct Scenery {
    pub world: SimWorld,
    pub cameras: Vec<CameraModel>,
    pub size: [u32; 2],
    pub positions: Vec<Vec<f64>>,
}

impl Scenery {
    pub fn new(case: &Case) -> Self {
        let design = ArmDesign {
            scene: Scene::by_name(&case.scene).expect("a known scene"),
            ..design_by_name(&case.arm).expect("a known arm")
        };
        let size = [case.width, case.width * 9 / 16];
        let positions = positions(&design, case);
        let world = SimWorld::new(design, Clock::manual());
        world.let_go();
        let places = PLACES[..case.cameras].iter();
        let cameras = places
            .map(|place| webcam_around(&world, *place, VIEW, size))
            .collect();
        Self {
            world,
            cameras,
            size,
            positions,
        }
    }

    fn go(&self, positions: &[f64]) {
        for (joint, &position) in positions.iter().enumerate() {
            self.world.push_joint(JointId(joint), position);
        }
    }

    /// The pictures of each camera, with the faults of a cheap webcam.
    pub fn albums(&self, seed: u64) -> Vec<Album> {
        let album = |(number, model): (usize, &CameraModel)| {
            let smaller = f64::from(self.size[0]) / 1280.0;
            let faults = WebcamFaults::poor(seed + number as u64).with_smaller_pixels(smaller);
            let camera = SimCamera::new(self.world.clone(), model.clone(), self.size);
            let mut camera = camera.with_faults(faults);
            let mut album = Album::new(number);
            for positions in &self.positions {
                self.go(positions);
                // The webcam sometimes repeats its last picture, so the first one does not count.
                // The real program averages four pictures.
                let frames = [0; 3].map(|_| camera.capture().expect("a picture"));
                album.add(&average(&frames[1..]), positions);
            }
            album
        };
        self.cameras.iter().enumerate().map(album).collect()
    }

    /// The link and depth at each pixel of a camera, at one of the positions.
    pub fn hits(&self, camera: usize, position: usize) -> Vec<Option<Hit>> {
        self.go(&self.positions[position]);
        let model = self.cameras[camera].clone();
        let camera = SimCamera::new(self.world.clone(), model, self.size);
        camera.true_hits().expect("an arm with a mesh")
    }
}

/// The start, and then random places around it that stay above the table.
fn positions(design: &ArmDesign, case: &Case) -> Vec<Vec<f64>> {
    let mut rng = StdRng::seed_from_u64(case.seed);
    let mesh = design.mesh.as_ref().expect("an arm with a mesh");
    let mut positions = vec![design.start.clone()];
    while positions.len() < case.positions {
        let joints = design.mechanism.joints.iter().zip(&design.start);
        let next: Vec<f64> = joints
            .map(|(joint, start)| {
                let [low, high] = joint.range.value;
                (start + rng.random_range(-SWING..SWING)).clamp(low, high)
            })
            .collect();
        let poses = link_poses(&design.mechanism, &next).expect("a valid design");
        let above = mesh.0.iter().zip(&poses).skip(2).all(|(facets, pose)| {
            facets
                .iter()
                .all(|facet| (pose * facet.corners[0].cast::<f64>()).z > 0.0)
        });
        if above {
            positions.push(next);
        }
    }
    positions
}
