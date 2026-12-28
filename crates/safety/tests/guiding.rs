//! A person moves the simulated arm by hand, under the safety rules.

use safety::{
    Guard, Limits,
    messages::{Mode, Request},
};
use sim::{Clock, SimMotorBus, SimWorld, desktop_arm};
use std::time::Duration;

const CYCLE: Duration = Duration::from_millis(20);

struct Bench {
    guard: Guard,
    world: SimWorld,
}

impl Bench {
    fn new() -> Self {
        let world = SimWorld::new(desktop_arm(), Clock::manual());
        let bus = SimMotorBus::new(world.clone());
        let guard = Guard::new(Box::new(bus), Limits::default()).unwrap();
        Self { guard, world }
    }

    fn ask(&mut self, request: Request) {
        self.guard.obey(request, self.world.clock().now());
    }

    fn run(&mut self, cycles: usize, hands: &[Option<f64>]) {
        for _ in 0..cycles {
            self.world.clock().wait(CYCLE);
            self.world.hold(hands);
            let now = self.world.clock().now();
            self.guard.obey(Request::Alive, now);
            self.guard.cycle(now);
        }
    }

    fn joints(&self) -> Vec<f64> {
        self.world.truth().joints
    }
}

const NO_HAND: [Option<f64>; 6] = [None; 6];

#[test]
fn a_hand_moves_the_arm_and_the_arm_stays_there() {
    let mut bench = Bench::new();
    bench.ask(Request::AreaIsClear);
    bench.ask(Request::Guide);
    assert_eq!(bench.guard.mode(), Mode::Guiding);
    let before = bench.joints();
    bench.run(150, &NO_HAND);
    let rest = bench.joints();
    for (a, b) in before.iter().zip(&rest) {
        assert!((a - b).abs() < 0.02, "the arm sinks by itself");
    }
    let hands = [Some(0.5), Some(0.9), None, None, None, None];
    bench.run(200, &hands);
    let held = bench.joints();
    println!("pulled to 0.5 and 0.9, arm at {held:.3?}");
    assert!((held[0] - 0.5).abs() < 0.12 && (held[1] - 0.9).abs() < 0.12);
    bench.run(150, &NO_HAND);
    for (a, b) in held.iter().zip(&bench.joints()) {
        assert!(
            (a - b).abs() < 0.05,
            "the arm does not stay where it was put"
        );
    }
    assert_eq!(bench.guard.mode(), Mode::Guiding);
}

#[test]
fn the_program_cannot_move_the_arm_while_a_person_guides_it() {
    let mut bench = Bench::new();
    bench.ask(Request::AreaIsClear);
    bench.ask(Request::Guide);
    let before = bench.joints();
    for motor in bench.guard.motors() {
        bench.ask(Request::Goal {
            motor: motor.id.clone(),
            position: 1.0,
        });
        bench.ask(Request::Caps {
            motor: motor.id,
            speed: 1.0,
            torque: 0.8,
        });
    }
    bench.ask(Request::AreaIsClear);
    bench.run(100, &NO_HAND);
    assert_eq!(bench.guard.mode(), Mode::Guiding);
    for (a, b) in before.iter().zip(&bench.joints()) {
        assert!((a - b).abs() < 0.02);
    }
}

#[test]
fn guiding_needs_a_clear_area_before_and_after() {
    let mut bench = Bench::new();
    bench.ask(Request::Guide);
    assert_eq!(bench.guard.mode(), Mode::Locked);
    bench.ask(Request::AreaIsClear);
    bench.ask(Request::Guide);
    bench.run(20, &NO_HAND);
    bench.ask(Request::EndGuide);
    assert_eq!(bench.guard.mode(), Mode::Locked);
    let motor = bench.guard.motors()[0].id.clone();
    bench.ask(Request::Goal {
        motor,
        position: 1.0,
    });
    bench.run(50, &NO_HAND);
    assert!(bench.joints()[0].abs() < 0.02);
}

#[test]
fn stop_ends_the_guiding() {
    let mut bench = Bench::new();
    bench.ask(Request::AreaIsClear);
    bench.ask(Request::Guide);
    bench.ask(Request::Stop);
    bench.run(10, &NO_HAND);
    assert_eq!(bench.guard.mode(), Mode::Stopped);
}

/// With too little torque the arm falls. The rule on speed must catch that.
#[test]
fn an_arm_that_falls_is_caught() {
    let world = SimWorld::new(desktop_arm(), Clock::manual());
    let bus = SimMotorBus::new(world.clone());
    let limits = Limits {
        guiding_speed: 0.2,
        ..Limits::default()
    };
    let guard = Guard::new(Box::new(bus), limits).unwrap();
    let mut bench = Bench { guard, world };
    bench.ask(Request::AreaIsClear);
    bench.ask(Request::Guide);
    bench.run(100, &[Some(2.5), None, None, None, None, None]);
    assert_eq!(bench.guard.mode(), Mode::Stopped);
    assert!(bench.guard.reason().unwrap().contains("too fast"));
    assert!(bench.joints()[0] < 0.5, "caught too late");
}
