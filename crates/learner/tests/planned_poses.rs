//! The machine goes to poses that are already decided while earlier pictures are still followed.
//! That saves time and must change nothing in the data.

use device::Camera;
use estimator::{Fit, Observations};
use learner::{Explorer, InformedExplorer, Plan, Tools, watch_arm};
use nalgebra::{Isometry3, Point3, Vector3};
use sim::{Clock, SimCamera, SimMotorBus, SimWorld, WebcamFaults, desktop_arm, webcam};
use std::time::Duration;
use vision::ClassicTracker;

const SIZE: [u32; 2] = [1280, 720];
const NOISE: f64 = 0.4;

/// An explorer that tells of its decided poses only when `may_tell`, and counts them.
struct Telling {
    explorer: InformedExplorer,
    may_tell: bool,
    told: usize,
}

impl Explorer for Telling {
    fn next(&mut self, seen: &Observations, reach: f64) -> Option<Vec<f64>> {
        self.explorer.next(seen, reach)
    }
    fn farther(&mut self, seen: &Observations, widest: f64) -> Option<Vec<f64>> {
        self.explorer.farther(seen, widest)
    }
    fn planned(&mut self) -> Option<Vec<f64>> {
        let planned = self.may_tell.then(|| self.explorer.planned()).flatten();
        self.told += usize::from(planned.is_some());
        planned
    }
    fn answer(&mut self) -> Option<Fit> {
        self.explorer.answer()
    }
}

/// The data of a run whose camera is bumped at that time, and how many poses were told early.
fn learn(may_tell: bool, bumped_at: Option<Duration>) -> (Observations, usize) {
    let world = SimWorld::new(desktop_arm(), Clock::manual());
    let eye = Point3::new(0.62, -0.42, 0.45);
    let model = webcam("test", eye, Point3::new(0.0, 0.0, 0.24), 58.0, SIZE);
    let camera = SimCamera::new(world.clone(), model, SIZE).with_faults(WebcamFaults::poor(1));
    let bump = camera.bump();
    let turn = Vector3::new(0.02, -0.04, 0.03);
    let change = Isometry3::new(Vector3::new(0.01, 0.0, 0.0), turn);
    let mut cameras: Vec<Box<dyn Camera>> = vec![Box::new(camera)];
    let clock = world.clock().clone();
    let mut bumped_at = bumped_at;
    let mut explorer = Telling {
        explorer: InformedExplorer::new(NOISE, 1),
        may_tell,
        told: 0,
    };
    let tools = Tools {
        bus: &mut SimMotorBus::new(world.clone()),
        cameras: &mut cameras,
        wait: &mut |time| {
            clock.wait(time);
            if bumped_at.take_if(|at| clock.now() > *at).is_some() {
                bump.by(change);
            }
        },
        tracker: &|| Box::<ClassicTracker>::default(),
        explorer: &mut explorer,
        progress: &mut |_| {},
        draft: &mut |_| {},
        rest: &mut |_| {},
    };
    let watched = watch_arm(tools, &Plan::default()).unwrap();
    println!(
        "{} s, {} poses",
        clock.now().as_secs(),
        watched.seen.motors.len()
    );
    (watched.seen, explorer.told)
}

fn assert_nothing_changes(bumped_at: Option<Duration>, views: usize) {
    let (waited, none) = learn(false, bumped_at);
    let (went_on, told) = learn(true, bumped_at);
    assert_eq!((none, waited.picture_sizes.len()), (0, views));
    assert!(told > 10, "only {told} poses were told early");
    assert!(waited == went_on, "the data are not the same");
}

#[test]
fn going_on_to_a_decided_pose_changes_nothing() {
    assert_nothing_changes(None, 1);
}

/// The bump comes among the poses that turn two joints.
#[test]
fn going_on_changes_nothing_when_a_camera_is_bumped() {
    assert_nothing_changes(Some(Duration::from_secs(200)), 2);
}

/// The bump comes when answers already correct the places.
#[test]
fn going_on_changes_nothing_when_a_camera_is_bumped_late() {
    assert_nothing_changes(Some(Duration::from_secs(300)), 2);
}
