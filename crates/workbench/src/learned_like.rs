//! A simulated machine, the model that learning might have made of it, and what its
//! cameras see.

use crate::devices::{PICTURE, SMALLER_PIXELS};
use device::Camera;
use mechanism::{CameraModel, JointId, Learned};
use mechanism::{Mechanism, link_poses, solve_passive};
use motion::Tip;
use motion::{ContactChecker, Surroundings, find_tips, point_under_pixel, tip_goals};
use nalgebra::{Isometry3, Point3, Unit, UnitQuaternion, Vector3};
use rand::{RngExt, SeedableRng, rngs::StdRng};
use sim::{Clock, SimCamera, SimWorld, WebcamFaults, webcam_around};
use vision::{Gray, Steady};

/// Errors that are given to the model: of each axis in degrees, and of each place as a
/// share of the reach.
const AXIS: f64 = 0.5;
const PLACE: f64 = 0.01;
const POINTS: usize = 30;

/// Where each tip should be.
pub type Aim = Vec<(usize, Point3<f64>)>;

/// A test setup: the true simulated machine and a slightly wrong model of it.
pub struct Trial {
    world: SimWorld,
    cameras: Vec<SimCamera>,
    /// The slightly wrong model.
    pub model: Mechanism,
    /// The first picture of each camera, taken at `start`.
    pub first: Vec<Steady>,
    /// Joint positions of the first pictures.
    pub start: Vec<f64>,
    /// The tips of the model.
    pub tips: Vec<Tip>,
    /// The spot of the true machine that each tip of the model stands for.
    spots: Vec<Point3<f64>>,
    random: StdRng,
}

/// A random direction of length 1.
fn any_way(random: &mut StdRng) -> Vector3<f64> {
    let mut part = || random.random_range(-1.0..1.0);
    Vector3::new(part(), part(), part()).normalize()
}

impl Trial {
    /// Builds the trial for the simulated machine of this name, with two poor cameras.
    pub fn new(name: &str) -> Self {
        let design = sim::design_by_name(name).unwrap();
        let (reach, start) = (design.reach(), design.start.clone());
        let mut random = StdRng::seed_from_u64(7);
        let mut model = design.mechanism.clone();
        for joint in &mut model.joints {
            let axis = joint.axis.value;
            let across = Unit::new_normalize(axis.cross(&any_way(&mut random)));
            let turn = UnitQuaternion::from_axis_angle(&across, AXIS.to_radians());
            joint.axis = Learned::estimated(turn * axis, 0.01);
            let mut origin: Isometry3<f64> = joint.origin.value;
            origin.translation.vector += PLACE * reach * any_way(&mut random);
            joint.origin = Learned::estimated(origin, 0.0);
        }
        let world = SimWorld::new(design, Clock::manual());
        world.let_go();
        let size = PICTURE;
        let views: Vec<CameraModel> = [[20.0, 25.0, 2.0], [80.0, 25.0, 2.0]]
            .map(|place| webcam_around(&world, place, 55.0, size))
            .to_vec();
        let cameras = views.iter().enumerate().map(|(seed, view)| {
            let camera = SimCamera::new(world.clone(), view.clone(), size);
            camera.with_faults(WebcamFaults::poor(seed as u64).with_smaller_pixels(SMALLER_PIXELS))
        });
        let mut trial = Self {
            cameras: cameras.collect(),
            first: vec![],
            start: start.clone(),
            tips: find_tips(&model),
            spots: vec![],
            model,
            world,
            random,
        };
        trial.model.cameras = views;
        let firsts = trial.pictures(&start);
        trial.first = trial.learn_points(&start, firsts);
        let truth = trial.world.truth().link_poses;
        let spot = |tip: &Tip| {
            let model = tip.place(&trial.model, &start).unwrap();
            truth[tip.link.0].inverse_transform_point(&model)
        };
        trial.spots = trial.tips.iter().map(spot).collect();
        trial
    }

    /// Puts the true machine at these joint positions and looks at it.
    pub fn pictures(&mut self, joints: &[f64]) -> Vec<Option<Gray>> {
        for (joint, &position) in joints.iter().enumerate() {
            self.world.push_joint(JointId(joint), position);
        }
        let cameras = self.cameras.iter_mut();
        cameras
            .map(|camera| {
                let frames: Vec<_> = (0..3).map(|_| camera.capture().unwrap()).collect();
                Some(vision::average(&frames))
            })
            .collect()
    }

    /// Gives each tip's part the points that learning would have found: clear marks
    /// that each camera sees on it at the start.
    fn learn_points(&mut self, start: &[f64], firsts: Vec<Option<Gray>>) -> Vec<Steady> {
        let poses = link_poses(&self.model, &solve_passive(&self.model, start)).unwrap();
        let views = self.model.cameras.clone();
        let mut steady = vec![];
        for ((number, view), picture) in views.iter().enumerate().zip(firsts) {
            let hits = self.cameras[number].true_hits().expect("a true shape");
            let picture = picture.unwrap();
            for tip in self.tips.clone() {
                let link = tip.link.0;
                let on_part = |x: usize, y: usize| {
                    hits[y * picture.width + x].is_some_and(|hit| hit.link == link)
                };
                for [x, y] in marks(&picture, on_part) {
                    let depth = f64::from(hits[y * picture.width + x].unwrap().depth);
                    let through = view.pose.value * Point3::new(0.0, 0.0, depth);
                    let pixel = [x as f64 + 0.5, y as f64 + 0.5];
                    let place = point_under_pixel(view, pixel, &through).unwrap();
                    let own = poses[link].inverse_transform_point(&place);
                    let point = Learned::estimated(own, 0.0);
                    self.model.links[link].points.push(point);
                }
            }
            let width = picture.width;
            let moves = |x: usize, y: usize| hits[y * width + x].is_some_and(|hit| hit.link > 0);
            steady.push(Steady::new(picture, moves));
        }
        steady
    }

    /// Targets for all tips that the model can reach, and the joints that it says
    /// bring them there.
    pub fn targets(&mut self, count: usize) -> Vec<(Aim, Vec<f64>)> {
        let around = Surroundings::default();
        let checker = ContactChecker::new(&self.model, &around, 0.0);
        let start = self.start.clone();
        let mut found = vec![];
        while found.len() < count {
            let pose: Vec<f64> = self
                .model
                .joints
                .iter()
                .zip(&start)
                .map(|(joint, here)| {
                    let [low, high] = joint.range.value;
                    let part = 0.25 * (high - low).min(2.0);
                    (here + part * self.random.random_range(-1.0..1.0)).clamp(low, high)
                })
                .collect();
            if !checker.is_free(&pose) {
                continue;
            }
            let places = self.tips.iter().enumerate();
            let aim: Vec<_> = places
                .map(|(n, tip)| (n, tip.place(&self.model, &pose).unwrap()))
                .collect();
            if let Ok(goal) = tip_goals(&self.model, &checker, &aim, &start) {
                found.push((aim, goal));
            }
        }
        found
    }

    /// How far each tip of the true machine is from its target, in millimeters.
    pub fn errors(&mut self, joints: &[f64], aim: &[(usize, Point3<f64>)]) -> Vec<f64> {
        for (joint, &position) in joints.iter().enumerate() {
            self.world.push_joint(JointId(joint), position);
        }
        let poses = self.world.truth().link_poses;
        aim.iter()
            .map(|&(tip, target)| {
                let place = poses[self.tips[tip].link.0] * self.spots[tip];
                1000.0 * (place - target).norm()
            })
            .collect()
    }
}

/// Places with the clearest detail on a part, apart from each other.
fn marks(picture: &Gray, on_part: impl Fn(usize, usize) -> bool) -> Vec<[usize; 2]> {
    let mut all = vec![];
    for y in 4..picture.height - 4 {
        for x in 4..picture.width - 4 {
            if !on_part(x, y) {
                continue;
            }
            // Detail across both directions, so that the place is clear.
            let mut sums = [0.0_f32; 3];
            for (dx, dy) in (0..25).map(|i| (i % 5, i / 5)) {
                let (u, v) = (x + dx - 2, y + dy - 2);
                let across = picture.at(u + 1, v) - picture.at(u - 1, v);
                let down = picture.at(u, v + 1) - picture.at(u, v - 1);
                sums[0] += across * across;
                sums[1] += down * down;
                sums[2] += across * down;
            }
            let [a, b, c] = sums;
            let clear = (a + b - ((a - b).powi(2) + 4.0 * c * c).sqrt()) / 2.0;
            all.push((clear, [x, y]));
        }
    }
    all.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut chosen: Vec<[usize; 2]> = vec![];
    for (_, [x, y]) in all {
        let apart = |other: &[usize; 2]| x.abs_diff(other[0]) + y.abs_diff(other[1]) > 9;
        if chosen.len() < POINTS && chosen.iter().all(apart) {
            chosen.push([x, y]);
        }
    }
    chosen
}
