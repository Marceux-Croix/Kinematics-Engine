//! Watches a simulated machine with exact point tracks and a given noise, and lets an
//! explorer choose the poses as the learning routine does. No picture is made, so the
//! structure search and the solver can be measured on their own.

use device::MotorBus;
use estimator::{Observations, Track};
use learner::{Explorer, Plan};
use mechanism::CameraModel;
use rand::{RngExt, SeedableRng, rngs::StdRng};
use sim::{SimMotorBus, SimWorld, see_points, surface_points};
use std::{collections::VecDeque, time::Duration};

/// Points on each link. A real tracker follows about 300 points for each camera.
const PER_LINK: usize = 24;

/// The poses go out step by step from the start, and every step is a look.
pub fn watch_exact(
    world: &SimWorld,
    views: &[CameraModel],
    size: [u32; 2],
    plan: &Plan,
    (noise, seed): (f64, u64),
    explorer: &mut dyn Explorer,
) -> Observations {
    let size = size.map(f64::from);
    let points = surface_points(world.design(), PER_LINK, seed);
    let mut rng = StdRng::seed_from_u64(seed);
    let mut bus = SimMotorBus::new(world.clone());
    let motors = bus.scan().expect("a simulated bus");
    let read = |bus: &mut SimMotorBus| -> Vec<f64> {
        let mut position = |id| bus.read(id).expect("a simulated motor").position;
        let all = motors.iter().map(|motor| position(&motor.id));
        all.map(|at| at.expect("a motor with feedback")).collect()
    };
    let start = read(&mut bus);
    let mut seen = Observations {
        picture_sizes: vec![size; views.len()],
        motors: vec![],
        tracks: (0..views.len())
            .flat_map(|camera| points.iter().map(move |_| Track::new(camera, vec![])))
            .collect(),
    };
    let mut look = |goal: &[f64], seen: &mut Observations| {
        for below in [plan.take_up, 0.0] {
            for (motor, goal) in motors.iter().zip(goal) {
                bus.set_goal(&motor.id, goal - below)
                    .expect("a simulated motor");
            }
            for _ in 0..60 {
                world.clock().wait(Duration::from_millis(20));
                world.truth();
            }
        }
        seen.motors.push(read(&mut bus));
        let joints = world.truth().joints;
        let mut tracks = seen.tracks.iter_mut();
        for view in views {
            for place in see_points(world.design(), view, size, &joints, &points) {
                let blurred = place.map(|at| at.map(|at| at + noise * gaussian(&mut rng)));
                let track = tracks.next().expect("one track for each view and point");
                track.pixels.push(blurred);
            }
        }
    };
    look(&start, &mut seen);
    let mut alone: VecDeque<(usize, f64)> = (0..start.len())
        .flat_map(|motor| [(motor, -plan.reach), (motor, plan.reach)])
        .collect();
    loop {
        let target = match alone.pop_front() {
            Some((motor, turn)) => {
                let mut target = start.clone();
                target[motor] += turn;
                Some(target)
            }
            None => explorer
                .farther(&seen, plan.widest)
                .or_else(|| explorer.next(&seen, plan.reach))
                .or_else(|| explorer.farther(&seen, plan.widest)),
        };
        let Some(target) = target else { return seen };
        let way = target.iter().zip(&start).map(|(a, b)| (a - b).abs());
        let steps = (way.fold(0.0, f64::max) / plan.step).ceil().max(1.0) as usize;
        for step in 1..=steps {
            let part = step as f64 / steps as f64;
            let goal = start.iter().zip(&target).map(|(a, b)| a + (b - a) * part);
            look(&goal.collect::<Vec<_>>(), &mut seen);
        }
    }
}

fn gaussian(rng: &mut StdRng) -> f64 {
    let (a, b): (f64, f64) = (rng.random_range(1e-12..1.0), rng.random_range(0.0..1.0));
    (-2.0 * a.ln()).sqrt() * (std::f64::consts::TAU * b).cos()
}
