//! Compares a learned machine of any structure with the real one: does each link go where the
//! learned machine says, also for motor positions that were not seen?

use device::MotorBus;
use mechanism::{CameraModel, Mechanism, link_poses, solve_passive};
use nalgebra::{Isometry3, Matrix3, Point3, Vector3};
use rand::{RngExt, SeedableRng, rngs::StdRng};
use sim::{SimMotorBus, SimWorld, Truth};
use std::time::Duration;

const TESTS: usize = 20;
/// The machine may be this many percent nearer or farther than it was learned.
const MOST_FARTHER: i32 = 60;

/// A place and the shift of the whole machine.
type Pair = (Point3<f64>, Vector3<f64>);

/// What was learned about one link.
pub struct Verdict {
    /// The learned link.
    pub learned: usize,
    /// The real link that it is.
    pub link: usize,
    pub is_known: bool,
    /// Largest error of its direction, in degrees.
    pub turn: f64,
    /// Largest error of its place, as a share of the size of the machine.
    pub shift: f64,
}

/// Test positions of the motors, within what was visited, and the real poses there.
pub struct Exam {
    pub start: Truth,
    pub moves: Vec<Vec<f64>>,
    pub poses: Vec<Truth>,
    size: f64,
}

/// Where the learned machine puts its links when its motors have moved by `moves` from
/// `reference`.
pub fn learned_poses(learned: &Mechanism, reference: &[f64], moves: &[f64]) -> Vec<Isometry3<f64>> {
    let position = |joint: usize| {
        let own = |name: &mechanism::MotorAddress| {
            let motor = learned.actuators.iter().position(|a| a.address == *name)?;
            Some(reference[motor] + moves[motor])
        };
        let joint = mechanism::JointId(joint);
        learned.actuation.joint_position(joint, own).unwrap_or(0.0)
    };
    let driven: Vec<f64> = (0..learned.joints.len()).map(position).collect();
    link_poses(learned, &solve_passive(learned, &driven)).unwrap()
}

impl Exam {
    /// `rest` holds the motor positions at the start, and `ranges` the visited movement of each
    /// motor from there.
    pub fn new(world: &SimWorld, start: Truth, rest: &[f64], ranges: &[[f64; 2]]) -> Self {
        let mut bus = SimMotorBus::new(world.clone());
        let motors = bus.scan().unwrap();
        let mut rng = StdRng::seed_from_u64(99);
        let mut go = |moves: &[f64]| {
            // Every pose is reached from below, as when the machine learned.
            for below in [0.05, 0.0] {
                for ((motor, rest), by) in motors.iter().zip(rest).zip(moves) {
                    bus.set_goal(&motor.id, rest + by - below).unwrap();
                }
                for _ in 0..200 {
                    world.clock().wait(Duration::from_millis(20));
                    world.truth();
                }
            }
            let there = motors.iter().zip(rest);
            let moved = there
                .map(|(motor, rest)| bus.read(&motor.id).unwrap().position.unwrap() - rest)
                .collect();
            (moved, world.truth())
        };
        let tests = (0..TESTS).map(|_| {
            let moves: Vec<f64> = ranges
                .iter()
                .map(|[low, high]| rng.random_range(low.min(-1e-3)..high.max(1e-3)))
                .collect();
            go(&moves)
        });
        let (moves, poses) = tests.unzip();
        Self {
            start,
            moves,
            poses,
            size: world.design().reach(),
        }
    }

    /// The motion of a real link from the start to a test pose, as `camera` sees it.
    fn real(&self, camera: &CameraModel, test: usize, link: usize) -> Isometry3<f64> {
        let eye = camera.pose.value;
        let motion = self.poses[test].link_poses[link] * self.start.link_poses[link].inverse();
        eye.inverse() * motion * eye
    }

    /// One verdict for each learned link, and where the whole machine really stands.
    /// `matches` names the real links that each learned part can be. Of these, or of all without
    /// a name, it is the one that moves most like it.
    pub fn judge(
        &self,
        learned: &Mechanism,
        reference: &[f64],
        cameras: &[CameraModel],
        matches: &[Vec<usize>],
    ) -> (Vec<Verdict>, Place) {
        // A camera that saw too little has no place in the learned machine.
        let has_place = |camera: &CameraModel| camera.pose.is_known();
        let judge = learned.cameras.iter().position(has_place).unwrap_or(0);
        let (eye, camera) = (learned.cameras[judge].pose.value, &cameras[judge]);
        let at = |moves: &[f64]| learned_poses(learned, reference, moves);
        let first = at(&vec![0.0; reference.len()]);
        let tests: Vec<_> = self.moves.iter().map(|moves| at(moves)).collect();
        let motions = |link: usize| -> Vec<Isometry3<f64>> {
            let motion = |poses: &Vec<Isometry3<f64>>| {
                eye.inverse() * poses[link] * first[link].inverse() * eye
            };
            tests.iter().map(motion).collect()
        };
        let places = |link: usize| -> Vec<Point3<f64>> {
            let own = learned.links[link].points.iter();
            own.map(|p| eye.inverse() * (first[link] * p.value))
                .collect()
        };
        let links: Vec<usize> = (1..learned.links.len())
            .filter(|&link| !places(link).is_empty())
            .collect();
        let all: Vec<Vector3<f64>> = links
            .iter()
            .flat_map(|&link| places(link))
            .map(|place| place.coords)
            .collect();
        let middle = all.iter().sum::<Vector3<f64>>() / all.len() as f64;
        let known = |link: usize| learned.joints[link - 1].axis.is_known();
        let is_any_known = links.iter().any(|&link| known(link));
        let parts: Vec<_> = links
            .iter()
            .map(|&link| (motions(link), places(link)))
            .collect();
        let truth: Vec<Vec<Isometry3<f64>>> = (0..self.start.link_poses.len())
            .map(|link| {
                (0..TESTS)
                    .map(|test| self.real(camera, test, link))
                    .collect()
            })
            .collect();
        // One camera hardly shows the distance. So the machine may stand nearer or farther
        // as a whole, and that is told apart from errors of the machine itself.
        let overlay = |step: i32| {
            let farther = f64::from(step) / 100.0;
            let shift = middle * farther;
            let matches: Vec<(usize, Sums)> = parts
                .iter()
                .zip(&links)
                .map(|((motions, places), link)| {
                    let own = &matches[link - 1];
                    let places: Vec<Pair> = places.iter().map(|place| (*place, shift)).collect();
                    (1..truth.len())
                        .filter(|real| own.is_empty() || own.contains(real))
                        .map(|real| (real, Sums::new(motions, &truth[real], &places)))
                        .min_by(|a, b| a.1.least().total_cmp(&b.1.least()))
                        .unwrap()
                })
                .collect();
            let counted = links.iter().zip(&matches);
            let whole = counted
                .filter(|(link, _)| known(**link) || !is_any_known)
                .fold(Sums::default(), |sum, (_, (_, own))| sum.plus(own));
            (farther, matches, whole)
        };
        let (farther, matches, whole) = (-MOST_FARTHER..=MOST_FARTHER)
            .map(overlay)
            .min_by(|a, b| a.2.least().total_cmp(&b.2.least()))
            .unwrap();
        let (size, shift) = (whole.size(), middle * farther);
        let verdicts = links
            .iter()
            .zip(&matches)
            .zip(&parts)
            .map(|((&link, (real, _)), (motions, places))| {
                let mut worst = [0.0_f64; 2];
                for (motion, truth) in motions.iter().zip(&truth[*real]) {
                    worst[0] = worst[0].max(motion.rotation.angle_to(&truth.rotation));
                    let middle = nalgebra::center(&places[0], &places[places.len() / 2]);
                    let real = |place: Point3<f64>| Point3::from((place.coords + shift) * size);
                    let miss = real(motion * middle) - truth * real(middle);
                    worst[1] = worst[1].max(miss.norm());
                }
                Verdict {
                    learned: link,
                    link: *real,
                    is_known: known(link),
                    turn: worst[0].to_degrees(),
                    shift: worst[1] / self.size,
                }
            })
            .collect();
        let place = Place {
            camera: judge,
            too_near: farther,
            shift,
        };
        (verdicts, place)
    }
}

/// Where the machine stands before a camera. One camera hardly shows the distance, and it is no
/// part of the machine.
pub struct Place {
    pub camera: usize,
    /// By what share the learned machine is too near.
    pub too_near: f64,
    /// Brings the learned places, in the frame of the camera, to their real distance.
    pub shift: Vector3<f64>,
}

/// Sums for the size `s` that brings `s * (motion p - turn p)` nearest to the real shifts.
#[derive(Clone, Copy, Default)]
struct Sums {
    own: f64,
    both: f64,
    real: f64,
}

impl Sums {
    fn new(motions: &[Isometry3<f64>], truth: &[Isometry3<f64>], places: &[Pair]) -> Self {
        let mut sums = Self::default();
        for (motion, truth) in motions.iter().zip(truth) {
            let turn: Matrix3<f64> = truth.rotation.to_rotation_matrix().into_inner();
            let real = truth.translation.vector;
            for (place, moved_by) in places {
                let there = (motion * place).coords + moved_by;
                let own: Vector3<f64> = there - turn * (place.coords + moved_by);
                sums.own += own.norm_squared();
                sums.both += own.dot(&real);
                sums.real += real.norm_squared();
            }
        }
        sums
    }

    fn plus(self, other: &Self) -> Self {
        Self {
            own: self.own + other.own,
            both: self.both + other.both,
            real: self.real + other.real,
        }
    }

    fn size(&self) -> f64 {
        (self.both / self.own.max(1e-30)).max(1e-9)
    }

    /// What is left at the best size, in the units of the real machine.
    fn least(&self) -> f64 {
        let size = self.size();
        size * size * self.own - 2.0 * size * self.both + self.real
    }
}
