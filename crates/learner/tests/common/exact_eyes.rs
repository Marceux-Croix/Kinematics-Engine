//! A camera and a tracker without drawn pictures: the picture holds the true joint positions as
//! numbers, and the tracker calculates from them where each point is. The whole learning routine
//! then runs in seconds, with errors that a test chooses.

use device::{Camera, CameraInfo, DeviceError, Frame};
use estimator::{Fit, Observations};
use learner::Explorer;
use mechanism::CameraModel;
use rand::{RngExt, SeedableRng, rngs::StdRng};
use sim::{ArmDesign, SimWorld, SurfacePoint, see_points, surface_points};
use std::{sync::Arc, time::Duration};
use vision::{Gray, Seen, Tracker};

const SIZE: [u32; 2] = [1280, 720];
/// Points on each link.
const PER_LINK: usize = 24;
/// Bits of one number in the picture.
const BITS: usize = 64;

/// Its pictures hold its own number and the joint positions, one bit in each pixel.
pub struct NumberCamera {
    pub world: SimWorld,
    pub number: u8,
}

impl Camera for NumberCamera {
    fn info(&self) -> CameraInfo {
        CameraInfo {
            name: self.number.to_string(),
            width: SIZE[0],
            height: SIZE[1],
        }
    }

    fn capture(&mut self) -> Result<Frame, DeviceError> {
        let mut rgb = vec![0; (SIZE[0] * SIZE[1] * 3) as usize];
        let joints = self.world.truth().joints;
        let numbers = std::iter::once(u64::from(self.number));
        let numbers = numbers.chain(joints.iter().map(|joint| joint.to_bits()));
        for (index, number) in numbers.enumerate() {
            for bit in 0..BITS {
                let pixel = 3 * (index * BITS + bit);
                rgb[pixel..pixel + 3].fill(255 * u8::from(number >> bit & 1 == 1));
            }
        }
        Ok(Frame {
            width: SIZE[0],
            height: SIZE[1],
            rgb,
            time: self.world.clock().now(),
        })
    }
}

/// Reads one number from a picture.
fn number(picture: &Gray, index: usize) -> u64 {
    let bits = &picture.values[index * BITS..][..BITS];
    let set = bits.iter().enumerate().filter(|(_, value)| **value > 128.0);
    set.map(|(bit, _)| 1 << bit).sum()
}

/// Knows the design, and gives each place with this error in pixels.
pub struct ExactTracker {
    design: Arc<ArmDesign>,
    cameras: Vec<CameraModel>,
    noise: f64,
    /// A point that jumps farther than this between two pictures is lost, in pixels.
    farthest: f64,
    rng: StdRng,
    points: Vec<SurfacePoint>,
    first: Vec<[f64; 2]>,
    last: Vec<Option<[f64; 2]>>,
}

impl ExactTracker {
    pub fn new(design: &Arc<ArmDesign>, cameras: &[CameraModel], noise: f64, seed: u64) -> Self {
        Self {
            design: design.clone(),
            cameras: cameras.to_vec(),
            noise,
            farthest: 120.0,
            rng: StdRng::seed_from_u64(seed),
            points: surface_points(design, PER_LINK, seed),
            first: vec![],
            last: vec![],
        }
    }

    fn places(&mut self, picture: &Gray) -> Vec<Option<[f64; 2]>> {
        let camera = &self.cameras[number(picture, 0) as usize];
        let joints = 1..=self.design.mechanism.joints.len();
        let joints: Vec<f64> = joints.map(|j| f64::from_bits(number(picture, j))).collect();
        let size = SIZE.map(f64::from);
        see_points(&self.design, camera, size, &joints, &self.points)
    }

    fn with_error(&mut self, place: [f64; 2]) -> [f64; 2] {
        place.map(|at| {
            let sum: f64 = (0..12).map(|_| self.rng.random::<f64>()).sum();
            at + self.noise * (sum - 6.0)
        })
    }
}

impl Tracker for ExactTracker {
    fn start(&mut self, first: Gray, _: &[Gray]) -> Vec<[f64; 2]> {
        let places = self.places(&first);
        let mut seen = places.iter().map(Option::is_some);
        self.points.retain(|_| seen.next() == Some(true));
        self.first = places.into_iter().flatten().collect();
        let first = self.first.clone().into_iter();
        first.map(|place| self.with_error(place)).collect()
    }

    fn next(&mut self, picture: Gray) -> Vec<Option<Seen>> {
        let places = self.places(&picture);
        let before = std::mem::take(&mut self.last);
        let mut found = vec![];
        for (place, (last, first)) in places.into_iter().zip(before.iter().zip(&self.first)) {
            // A lost point can be found again near its first place.
            let from = last.unwrap_or(*first);
            let kept = place.filter(|[x, y]| (x - from[0]).hypot(y - from[1]) < self.farthest);
            self.last.push(kept);
            found.push(kept);
        }
        let sharp =
            |place: Option<[f64; 2]>| place.map(|place| Seen::sharp(self.with_error(place)));
        found.into_iter().map(sharp).collect()
    }

    fn restart(&mut self) {
        self.last = self.first.iter().copied().map(Some).collect();
    }
}

/// Keeps the answers of an explorer for itself. The learning corrects places with an answer by
/// looking at the pictures again, and these pictures show nothing.
pub struct Silent<E>(pub E);

impl<E: Explorer> Explorer for Silent<E> {
    fn next(&mut self, seen: &Observations, reach: f64) -> Option<Vec<f64>> {
        self.0.next(seen, reach)
    }
    fn farther(&mut self, seen: &Observations, widest: f64) -> Option<Vec<f64>> {
        self.0.farther(seen, widest)
    }
    fn planned(&mut self) -> Option<Vec<f64>> {
        self.0.planned()
    }
    fn answer(&mut self) -> Option<Fit> {
        None
    }
}

/// Lets simulated time pass in steps that the simulation does not skip.
pub fn wait(world: &SimWorld, time: Duration) {
    world.clock().wait(time);
    world.truth();
}
