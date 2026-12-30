//! How many points the tracker keeps while the simulated arm swings, seen by a poor
//! webcam. Points on the outer links jump far between two pictures.

use device::{Camera, MotorBus};
use nalgebra::Point3;
use neural::{Model, NeuralTracker, TrackerFiles};
use sim::*;
use std::{path::Path, sync::Arc, time::Duration};
use vision::{ClassicTracker, Gray, Tracker, average};

const SIZE: [u32; 2] = [1280, 720];

struct Scene {
    world: SimWorld,
    bus: SimMotorBus,
    camera: SimCamera,
}

impl Scene {
    fn new(seed: u64) -> Self {
        let world = SimWorld::new(desktop_arm(), Clock::manual());
        let eye = Point3::new(0.62, -0.42, 0.45);
        let model = webcam("test", eye, Point3::new(0.0, 0.0, 0.24), 58.0, SIZE);
        let camera = SimCamera::new(world.clone(), model, SIZE);
        Self {
            bus: SimMotorBus::new(world.clone()),
            camera: camera.with_faults(WebcamFaults::poor(seed)),
            world,
        }
    }

    fn wait(&self, cycles: usize) {
        for _ in 0..cycles {
            self.world.clock().wait(Duration::from_millis(20));
            self.world.truth();
        }
    }

    /// Turns one motor away from the start and takes a picture.
    fn look(&mut self, motor: usize, turn: f64, start: &[f64]) -> Gray {
        let motors = self.bus.scan().unwrap();
        for (index, info) in motors.iter().enumerate() {
            let away = if index == motor { turn } else { 0.0 };
            self.bus.set_goal(&info.id, start[index] + away).unwrap();
        }
        self.wait(60);
        let frames: Vec<_> = (0..4)
            .map(|_| {
                self.wait(2);
                self.camera.capture().unwrap()
            })
            .collect();
        average(&frames)
    }
}

#[test]
fn the_classical_tracker_keeps_points_while_the_arm_swings() {
    let (right, wrong) = shares(&mut ClassicTracker::default());
    assert!(wrong < 1.0 / 12.0, "points slide on the arm");
    assert!(right > 0.3);
}

#[test]
fn the_neural_tracker_keeps_most_points_while_the_arm_swings() {
    let folder = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../models/locotrack");
    let files = TrackerFiles::in_folder(&folder).expect("the model files are in the repository");
    let model = Arc::new(Model::load(&files).unwrap());
    let fault = Arc::default();
    let (right, wrong) = shares(&mut NeuralTracker::new(model, Arc::clone(&fault)));
    assert_eq!(*fault.lock().unwrap(), None);
    // Points on plain places slide more often than clear ones (22 of 102 here, against 45 of
    // 642). They count for less in the solution, and small parts have few others.
    assert!(wrong < 0.1, "points slide on the arm");
    assert!(right > 0.75);
}

/// After five steps of each motor: the share of the visible points on the moving links that
/// is followed at the right place, and the share of the followed ones at a wrong place.
fn shares(tracker: &mut dyn Tracker) -> (f64, f64) {
    let mut scene = Scene::new(3);
    let motors = scene.bus.scan().unwrap();
    let start: Vec<f64> = motors
        .iter()
        .map(|m| scene.bus.read(&m.id).unwrap().position.unwrap())
        .collect();
    let first = scene.look(0, 0.0, &start);
    let mut moving = vec![];
    for motor in 0..6 {
        moving.push(scene.look(motor, 0.18, &start));
        moving.push(scene.look(motor, -0.18, &start));
    }
    scene.look(0, 0.0, &start);
    let places = tracker.start(first, &moving);
    let lens = scene.camera.true_model().clone();
    let truth = scene.world.truth();
    // The spot on the arm that each point shows: the nearest of many known ones.
    let spots = surface_points(scene.world.design(), 4000, 9);
    let size = SIZE.map(f64::from);
    let seen = see_points(scene.world.design(), &lens, size, &truth.joints, &spots);
    let spot_of: Vec<Option<usize>> = places
        .iter()
        .map(|place| {
            let away = |s: usize| seen[s].map(|p| (p[0] - place[0]).hypot(p[1] - place[1]));
            let near = (0..spots.len()).filter_map(|s| Some((away(s)?, s)));
            let (distance, spot) = near.min_by(|a, b| a.0.total_cmp(&b.0))?;
            (distance < 2.0).then_some(spot)
        })
        .collect();
    let mut shares = vec![];
    let (mut wrong, mut all) = (0, 0);
    for motor in 1..5 {
        for sign in [-1.0, 1.0] {
            tracker.restart();
            let mut now = vec![];
            for step in 1..=5 {
                now = tracker.next(scene.look(motor, sign * 0.09 * f64::from(step), &start));
                let on_arm = now.iter().zip(&spot_of);
                let kept = on_arm.filter(|(now, spot)| {
                    now.is_some() && spot.is_some_and(|s| spots[s].link > motor)
                });
                print!("{} ", kept.count());
            }
            let joints = scene.world.truth().joints;
            let true_places = see_points(scene.world.design(), &lens, size, &joints, &spots);
            let (mut visible, mut followed, mut right) = (0, 0, 0);
            for (spot, now) in spot_of.iter().zip(&now) {
                let Some(spot) = spot.filter(|&s| spots[s].link > motor) else {
                    continue;
                };
                let Some(truth) = true_places[spot] else {
                    continue;
                };
                visible += 1;
                if let Some(now) = now {
                    followed += 1;
                    let miss = (now.place[0] - truth[0]).hypot(now.place[1] - truth[1]);
                    right += usize::from(miss < 5.0);
                }
            }
            println!(
                "motor {} {sign:+}: {visible} visible, {followed} followed, {right} right",
                motor + 1
            );
            shares.push(right as f64 / visible as f64);
            wrong += followed - right;
            all += followed;
        }
    }
    let mean = shares.iter().sum::<f64>() / shares.len() as f64;
    println!("share that is followed: {mean:.2}, {wrong} of {all} wrong");
    (mean, wrong as f64 / all as f64)
}
