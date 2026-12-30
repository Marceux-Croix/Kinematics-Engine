//! Moves far out end where something holds the machine.

use device::Camera;
use estimator::Observations;
use learner::{Explorer, Plan, Tools, watch_arm};
use sim::*;
use vision::ClassicTracker;

const SIZE: [u32; 2] = [640, 360];

/// Asks for one far turn to each side and nothing else.
struct FarTurns(Vec<f64>);

impl Explorer for FarTurns {
    fn next(&mut self, _seen: &Observations, _reach: f64) -> Option<Vec<f64>> {
        None
    }

    fn farther(&mut self, seen: &Observations, widest: f64) -> Option<Vec<f64>> {
        let share = self.0.pop()?;
        Some(vec![seen.motors[0][0] + share * widest])
    }
}

#[test]
fn a_far_turn_ends_at_a_stop_and_the_machine_comes_back() {
    let design = four_bar(3);
    let Coupling::Linked(linkage) = &design.coupling else {
        panic!("a four-bar is a linkage");
    };
    let stops = linkage.stops[0];
    let world = SimWorld::new(design, Clock::manual());
    let model = webcam_around(&world, [30.0, 25.0, 2.0], 55.0, SIZE);
    let mut cameras: Vec<Box<dyn Camera>> =
        vec![Box::new(SimCamera::new(world.clone(), model, SIZE))];
    let clock = world.clock().clone();
    let plan = Plan {
        widest: 4.0,
        step: 0.3,
        pictures: 1,
        ..Plan::default()
    };
    let seen = watch_arm(
        Tools {
            bus: &mut SimMotorBus::new(world),
            cameras: &mut cameras,
            wait: &mut |time| clock.wait(time),
            tracker: &|| Box::<ClassicTracker>::default(),
            explorer: &mut FarTurns(vec![1.0, -1.0]),
            progress: &mut |_| {},
            draft: &mut |_| {},
            rest: &mut |_| {},
        },
        &plan,
    )
    .unwrap()
    .seen;
    let turns: Vec<f64> = seen.motors.iter().map(|motors| motors[0]).collect();
    let [low, high] = [f64::min, f64::max].map(|pick| turns.iter().copied().reduce(pick).unwrap());
    println!("stops {stops:.2?}, went from {low:.2} to {high:.2}");
    assert!(high <= stops[1] + 0.05 && high > stops[1] - 0.6);
    assert!(low >= stops[0] - 0.05 && low < stops[0] + 0.6);
    assert_eq!(seen.tracks[0].pixels.len(), seen.motors.len());
}
