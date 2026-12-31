//! The safety rules for a motor that reports only its position, no speed and no load.

use device::{DeviceError, MotorBus, MotorId, MotorInfo, MotorState};
use safety::{
    Guard, Limits,
    messages::{Mode, Request},
};
use std::{
    sync::{Arc, Mutex},
    time::Duration,
};

const CYCLE: Duration = Duration::from_millis(20);

/// A motor that turns at its speed cap toward its goal.
struct Motor {
    time: Duration,
    position: f64,
    goal: f64,
    speed: f64,
    /// Something holds it.
    held: bool,
    /// Cycles that it still stands before it starts to turn.
    asleep: u32,
}

#[derive(Clone)]
struct Bare(Arc<Mutex<Motor>>);

impl Bare {
    fn step(&self) {
        let mut motor = self.0.lock().unwrap();
        motor.time += CYCLE;
        if motor.asleep > 0 {
            motor.asleep -= 1;
        } else if !motor.held {
            let most = motor.speed * CYCLE.as_secs_f64();
            motor.position += (motor.goal - motor.position).clamp(-most, most);
        }
    }
}

impl MotorBus for Bare {
    fn scan(&mut self) -> Result<Vec<MotorInfo>, DeviceError> {
        Ok(vec![MotorInfo {
            id: MotorId("m".into()),
            model: "bare".into(),
            range: [-10.0, 10.0],
            max_speed: 3.0,
            reports_position: true,
            counts_position: false,
            reports_load: false,
        }])
    }
    fn read(&mut self, id: &MotorId) -> Result<MotorState, DeviceError> {
        let motor = self.0.lock().unwrap();
        Ok(MotorState {
            id: id.clone(),
            time: motor.time,
            position: Some(motor.position),
            velocity: None,
            load: None,
            temperature_celsius: None,
            power_watts: None,
        })
    }
    fn set_goal(&mut self, _: &MotorId, position: f64) -> Result<(), DeviceError> {
        self.0.lock().unwrap().goal = position;
        Ok(())
    }
    fn set_caps(&mut self, _: &MotorId, speed: f64, _: f64) -> Result<(), DeviceError> {
        self.0.lock().unwrap().speed = speed;
        Ok(())
    }
    fn set_torque(&mut self, _: &MotorId, _: bool) -> Result<(), DeviceError> {
        Ok(())
    }
}

struct Bench {
    guard: Guard,
    motor: Bare,
}

impl Bench {
    fn ready() -> Self {
        let motor = Bare(Arc::new(Mutex::new(Motor {
            time: Duration::ZERO,
            position: 0.0,
            goal: 0.0,
            speed: 0.0,
            held: false,
            asleep: 0,
        })));
        let guard = Guard::new(Box::new(motor.clone()), Limits::default()).unwrap();
        let mut bench = Self { guard, motor };
        bench.ask(Request::AreaIsClear);
        bench
    }

    fn now(&self) -> Duration {
        self.motor.0.lock().unwrap().time
    }

    fn position(&self) -> f64 {
        self.motor.0.lock().unwrap().position
    }

    fn ask(&mut self, request: Request) {
        self.guard.obey(request, self.now());
    }

    fn goal(&mut self, position: f64) {
        let motor = MotorId("m".into());
        self.ask(Request::Goal { motor, position });
    }

    /// Lets one cycle pass without a word from the core.
    fn cycle(&mut self) {
        self.motor.step();
        self.guard.cycle(self.now());
    }

    /// Sends a goal in each cycle. Returns the first cycle after which the machine is stopped.
    fn stream(&mut self, cycles: u32, goal: impl Fn(u32) -> f64) -> Option<u32> {
        (0..cycles).find(|cycle| {
            self.goal(goal(*cycle));
            self.cycle();
            self.guard.mode() == Mode::Stopped
        })
    }
}

#[test]
fn silence_of_the_core_stops_a_motor_without_a_speed() {
    let mut bench = Bench::ready();
    bench.goal(0.6);
    (0..10).for_each(|_| bench.cycle());
    assert_eq!(bench.guard.mode(), Mode::Stopped);
    assert!(bench.guard.reason().unwrap().contains("stopped answering"));
    assert!(bench.position() < 0.2, "stopped too late");
}

#[test]
fn silence_is_harmless_while_that_motor_stands() {
    let mut bench = Bench::ready();
    (0..100).for_each(|_| bench.cycle());
    assert_eq!(bench.guard.mode(), Mode::Ready);
}

#[test]
fn guiding_does_not_start_while_that_motor_moves() {
    let mut bench = Bench::ready();
    assert_eq!(bench.stream(10, |_| 0.4), None);
    bench.ask(Request::Guide);
    assert_eq!(bench.guard.mode(), Mode::Ready);
    assert_eq!(bench.stream(60, |_| 0.4), None);
    bench.ask(Request::Guide);
    assert_eq!(bench.guard.mode(), Mode::Guiding);
}

#[test]
fn a_fall_in_the_hand_is_caught_without_a_speed() {
    let mut bench = Bench::ready();
    bench.ask(Request::Guide);
    // Its own torque does nothing against the fall.
    bench.motor.0.lock().unwrap().held = true;
    for _ in 0..5 {
        bench.motor.0.lock().unwrap().position += 0.05;
        bench.ask(Request::Alive);
        bench.cycle();
    }
    assert_eq!(bench.guard.mode(), Mode::Stopped);
    assert!(bench.guard.reason().unwrap().contains("too fast"));
}

#[test]
fn a_blocked_motor_is_found_whatever_the_goals_do() {
    let goals: [fn(u32) -> f64; 3] = [
        |_| 0.4,
        |cycle| 0.1 + 0.002 * f64::from(cycle),
        |cycle| if cycle % 2 == 0 { 0.4 } else { -0.4 },
    ];
    for (number, goal) in goals.iter().enumerate() {
        let mut bench = Bench::ready();
        bench.motor.0.lock().unwrap().held = true;
        let at = bench.stream(100, goal);
        assert!(at.is_some_and(|at| at <= 30), "goal {number}: {at:?}");
        assert!(bench.guard.reason().unwrap().contains("does not reach"));
    }
}

#[test]
fn a_motor_that_is_blocked_on_the_way_is_found() {
    let mut bench = Bench::ready();
    let goal = |cycle: u32| 0.02 * f64::from(cycle);
    assert_eq!(bench.stream(20, goal), None);
    bench.motor.0.lock().unwrap().held = true;
    assert!(bench.stream(40, |cycle| goal(cycle + 20)).is_some());
}

#[test]
fn normal_motion_is_not_a_block() {
    let wave = |cycle: u32| 0.5 * (f64::from(cycle) * 0.03).sin();
    let turns = |cycle: u32| if cycle % 40 < 20 { 0.5 } else { -0.5 };
    let steps = |cycle: u32| 0.3 * f64::from(cycle / 50);
    let mut bench = Bench::ready();
    assert_eq!(bench.stream(600, wave), None, "a wave");
    let mut bench = Bench::ready();
    assert_eq!(bench.stream(600, turns), None, "a goal that reverses");
    let mut bench = Bench::ready();
    assert_eq!(bench.stream(600, steps), None, "steps and holding");
}

#[test]
fn a_slow_motor_and_a_slow_start_are_not_a_block() {
    let mut bench = Bench::ready();
    let motor = MotorId("m".into());
    let (speed, torque) = (0.03, 0.5);
    bench.ask(Request::Caps {
        motor,
        speed,
        torque,
    });
    let turns = |cycle: u32| if cycle % 200 < 100 { 0.5 } else { -0.5 };
    assert_eq!(bench.stream(1000, turns), None, "a slow motor");

    let mut bench = Bench::ready();
    bench.motor.0.lock().unwrap().asleep = 10;
    let goal = |cycle: u32| 0.1 + 0.02 * f64::from(cycle);
    assert_eq!(bench.stream(100, goal), None, "a slow start");
}
