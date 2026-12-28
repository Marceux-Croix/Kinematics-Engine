//! The learning routine: small moves of one motor at a time, then mixed moves.

use crate::look::{Eyes, LearnError};
use device::{Camera, MotorBus, MotorId};
use estimator::{Observations, Track};
use rand::{RngExt, SeedableRng, rngs::StdRng};
use std::time::Duration;
use vision::{Gray, Tracker};

pub struct Plan {
    /// Farthest move of a motor from its start, in radians.
    pub reach: f64,
    /// Largest move between two looks. The tracker must bridge it.
    pub step: f64,
    pub mixed_moves: usize,
    /// Each pose is reached from this far below, in radians. It must be more than
    /// the play in the gears.
    pub take_up: f64,
    /// Pictures averaged for each look.
    pub pictures: usize,
    pub seed: u64,
}

impl Default for Plan {
    fn default() -> Self {
        Self {
            reach: 0.45,
            step: 0.09,
            mixed_moves: 14,
            take_up: 0.05,
            pictures: 4,
            seed: 1,
        }
    }
}

/// Moves the arm around its present pose and returns what the cameras saw.
/// `tracker` makes one tracker for each camera. `progress` hears how much is done,
/// from 0 to 1.
pub fn watch_arm(
    bus: &mut dyn MotorBus,
    cameras: &mut [Box<dyn Camera>],
    wait: &mut dyn FnMut(Duration),
    plan: &Plan,
    tracker: &dyn Fn() -> Box<dyn Tracker>,
    progress: &mut dyn FnMut(f64),
) -> Result<Observations, LearnError> {
    let found = bus.scan()?;
    let motors: Vec<MotorId> = found
        .into_iter()
        .filter(|motor| motor.reports_position)
        .map(|motor| motor.id)
        .collect();
    if motors.is_empty() {
        return Err(LearnError::NoMotors);
    }
    let picture_sizes = cameras.iter().map(|camera| {
        let info = camera.info();
        [f64::from(info.width), f64::from(info.height)]
    });
    let mut seen = Observations {
        picture_sizes: picture_sizes.collect(),
        ..Default::default()
    };
    let mut trackers: Vec<_> = cameras.iter().map(|_| tracker()).collect();
    let mut eyes = Eyes {
        bus,
        cameras,
        wait,
        motors,
        pictures: plan.pictures,
    };

    let start = eyes.positions()?;
    eyes.move_from_below(&start, plan.take_up)?;
    let first = eyes.look()?;
    seen.motors.push(eyes.positions()?);
    let moving = show_movement(&mut eyes, &start, plan.step)?;
    for (camera, picture) in first.into_iter().enumerate() {
        let moved: Vec<Gray> = moving.iter().map(|views| views[camera].clone()).collect();
        for place in trackers[camera].start(picture, &moved) {
            seen.tracks.push(Track {
                camera,
                pixels: vec![Some(place)],
            });
        }
    }

    let targets = targets(&start, plan);
    let count = targets.len();
    for (index, target) in targets.into_iter().enumerate() {
        progress(index as f64 / count as f64);
        let farthest = target.iter().zip(&start).map(|(a, b)| (a - b).abs());
        let steps = (farthest.fold(0.0, f64::max) / plan.step).ceil().max(1.0) as usize;
        trackers.iter_mut().for_each(|tracker| tracker.restart());
        for step in 1..=steps {
            let part = step as f64 / steps as f64;
            let goal: Vec<f64> = start
                .iter()
                .zip(&target)
                .map(|(a, b)| a + (b - a) * part)
                .collect();
            eyes.move_from_below(&goal, plan.take_up)?;
            seen.motors.push(eyes.positions()?);
            let mut places = vec![];
            for (tracker, picture) in trackers.iter_mut().zip(eyes.look()?) {
                places.extend(tracker.next(picture));
            }
            for (track, place) in seen.tracks.iter_mut().zip(places) {
                track.pixels.push(place);
            }
        }
        eyes.move_to(&start)?;
    }
    Ok(seen)
}

/// Moves each motor a little and back, and takes a picture each time.
fn show_movement(eyes: &mut Eyes, start: &[f64], step: f64) -> Result<Vec<Vec<Gray>>, LearnError> {
    let mut views = vec![];
    for motor in 0..start.len() {
        for direction in [-1.0, 1.0] {
            let mut goal = start.to_vec();
            goal[motor] += direction * step;
            eyes.move_to(&goal)?;
            views.push(eyes.look()?);
        }
    }
    eyes.move_to(start)?;
    Ok(views)
}

/// Each motor alone in both directions, then random mixes.
fn targets(start: &[f64], plan: &Plan) -> Vec<Vec<f64>> {
    let mut rng = StdRng::seed_from_u64(plan.seed);
    let alone = (0..start.len()).flat_map(|motor| {
        [-plan.reach, plan.reach].map(|turn| {
            let mut target = start.to_vec();
            target[motor] += turn;
            target
        })
    });
    let mut targets: Vec<Vec<f64>> = alone.collect();
    for _ in 0..plan.mixed_moves {
        let mix = start
            .iter()
            .map(|q| q + rng.random_range(-plan.reach..plan.reach));
        targets.push(mix.collect());
    }
    targets
}
