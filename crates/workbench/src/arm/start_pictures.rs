//! What learning would keep of the start position of a simulated machine, without the learning.

use crate::devices::open_camera;
use device::Camera;
use learner::StartLook;
use mechanism::JointId;
use sim::{Clock, SimWorld};
use vision::{ClassicTracker, Gray, Steady, Tracker, Usual, VISIBLE_CHANGE, average};

/// The turns with which the learning finds out how a motor moves the points, and those that show
/// what belongs to the machine.
const STEP: f64 = 0.09;
const SWING: f64 = 0.18;

/// A machine that a test puts anywhere, and its cameras.
struct Stage {
    world: SimWorld,
    cameras: Vec<Box<dyn Camera>>,
    start: Vec<f64>,
}

impl Stage {
    /// The pictures with one motor turned from the start position.
    fn look(&mut self, motor: usize, turn: f64) -> Vec<Gray> {
        let actuation = &self.world.design().mechanism.actuation;
        let mut joints = self.start.clone();
        for term in &actuation.terms {
            let name = &self.world.design().mechanism.actuators[motor].address;
            if term.motor == *name {
                joints[term.joint.0] += term.ratio * turn;
            }
        }
        for (joint, &position) in joints.iter().enumerate() {
            self.world.push_joint(JointId(joint), position);
        }
        let cameras = self.cameras.iter_mut();
        cameras
            .map(|camera| {
                let frames: Vec<_> = (0..4).map(|_| camera.capture().unwrap()).collect();
                average(&frames)
            })
            .collect()
    }
}

/// The start look of the machine with this name, seen by these cameras. The start position is where
/// a simulated machine begins, with each joint turned by `off`.
pub fn start_look(name: &str, cameras: &[&str], off: &[f64]) -> StartLook {
    let design = sim::design_by_name(name).unwrap();
    let start = design.start.iter().enumerate();
    let start = start.map(|(joint, at)| at + off.get(joint).unwrap_or(&0.0));
    let start: Vec<f64> = start.collect();
    let motors = design.mechanism.actuators.iter();
    let motors: Vec<String> = motors.map(|a| a.address.0.clone()).collect();
    let world = SimWorld::new(design, Clock::manual());
    world.let_go();
    let cameras = cameras.iter();
    let cameras = cameras.flat_map(|name| open_camera(name, Some(&world)).unwrap());
    let mut stage = Stage {
        cameras: cameras.collect(),
        world,
        start,
    };
    let first = stage.look(0, 0.0);
    let swings: Vec<Vec<Gray>> = (0..motors.len())
        .flat_map(|motor| [(motor, -SWING), (motor, SWING)])
        .map(|(motor, turn)| stage.look(motor, turn))
        .collect();
    let views = first.into_iter().enumerate().map(|(camera, first)| {
        let moved: Vec<Gray> = swings.iter().map(|views| views[camera].clone()).collect();
        let usual = Usual::new(&first);
        let width = first.width;
        let steady = Steady::new(first.clone(), |x, y| {
            let index = y * width + x;
            moved
                .iter()
                .any(|now| usual.differs(now, index, VISIBLE_CHANGE))
        });
        let places = ClassicTracker::default().start(first, &moved);
        (steady, places)
    });
    let views = views.collect();
    let turns: Vec<_> = (0..motors.len())
        .map(|motor| {
            (
                motor,
                STEP,
                [-STEP, STEP].map(|turn| stage.look(motor, turn)),
            )
        })
        .collect();
    StartLook::from_swings(motors, views, &turns)
}
