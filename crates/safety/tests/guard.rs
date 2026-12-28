//! The safety rules, checked against a simulated arm and against broken motors.

use device::{DeviceError, MotorBus, MotorId, MotorInfo, MotorState};
use safety::{
    Guard, Limits,
    messages::{Mode, Request},
};
use sim::{Clock, SimMotorBus, SimWorld, desktop_arm};
use std::{
    sync::{
        Arc,
        atomic::{AtomicU8, Ordering},
    },
    time::Duration,
};

const CYCLE: Duration = Duration::from_millis(20);

/// Passes everything through to the simulated arm, unless told to break.
struct Breakable {
    inner: SimMotorBus,
    fault: Arc<AtomicU8>,
}

const LOSE_FEEDBACK: u8 = 1;
const OVERLOAD: u8 = 2;
const HEAT: u8 = 3;

impl MotorBus for Breakable {
    fn scan(&mut self) -> Result<Vec<MotorInfo>, DeviceError> {
        self.inner.scan()
    }
    fn read(&mut self, id: &MotorId) -> Result<MotorState, DeviceError> {
        let mut state = self.inner.read(id)?;
        match self.fault.load(Ordering::SeqCst) {
            LOSE_FEEDBACK if id.0 == "3" => return Err(DeviceError::Lost("cable".into())),
            OVERLOAD if id.0 == "3" => state.load = Some(-0.95),
            HEAT if id.0 == "3" => state.temperature_celsius = Some(80.0),
            _ => {}
        }
        Ok(state)
    }
    fn set_goal(&mut self, id: &MotorId, position: f64) -> Result<(), DeviceError> {
        self.inner.set_goal(id, position)
    }
    fn set_caps(&mut self, id: &MotorId, speed: f64, torque: f64) -> Result<(), DeviceError> {
        self.inner.set_caps(id, speed, torque)
    }
    fn set_torque(&mut self, id: &MotorId, on: bool) -> Result<(), DeviceError> {
        self.inner.set_torque(id, on)
    }
}

struct Bench {
    guard: Guard,
    world: SimWorld,
    fault: Arc<AtomicU8>,
}

impl Bench {
    fn new() -> Self {
        let world = SimWorld::new(desktop_arm(), Clock::manual());
        let fault = Arc::default();
        let bus = Breakable {
            inner: SimMotorBus::new(world.clone()),
            fault: Arc::clone(&fault),
        };
        let guard = Guard::new(Box::new(bus), Limits::default()).unwrap();
        Self {
            guard,
            world,
            fault,
        }
    }

    fn ready() -> Self {
        let mut bench = Self::new();
        bench.ask(Request::AreaIsClear);
        bench
    }

    fn ask(&mut self, request: Request) {
        let now = self.world.clock().now();
        self.guard.obey(request, now);
    }

    fn goal(&mut self, motor: &str, position: f64) {
        let motor = MotorId(motor.into());
        self.ask(Request::Goal { motor, position });
    }

    fn run(&mut self, cycles: usize, alive: bool) {
        for _ in 0..cycles {
            self.world.clock().wait(CYCLE);
            if alive {
                self.ask(Request::Alive);
            }
            self.guard.cycle(self.world.clock().now());
        }
    }

    fn joint(&self, joint: usize) -> f64 {
        self.world.truth().joints[joint]
    }
}

#[test]
fn nothing_moves_until_a_person_confirms() {
    let mut bench = Bench::new();
    bench.goal("1", 0.3);
    bench.run(50, true);
    assert_eq!(bench.guard.mode(), Mode::Locked);
    assert!(bench.joint(0).abs() < 1e-3);
    bench.ask(Request::AreaIsClear);
    bench.goal("1", 0.3);
    bench.run(50, true);
    assert!((bench.joint(0) - 0.3).abs() < 1e-2);
}

/// Motor 3 breaks while motor 1 turns. The whole arm must be still within 100 ms.
fn stops_in_time(fault: u8, word: &str) {
    let mut bench = Bench::ready();
    bench.goal("1", 0.6);
    bench.run(15, true);
    bench.fault.store(fault, Ordering::SeqCst);
    let mut cycles = 0;
    while bench.guard.mode() != Mode::Stopped {
        bench.run(1, true);
        cycles += 1;
        assert!(cycles <= 5, "no stop within 100 ms");
    }
    assert!(bench.guard.reason().unwrap().contains(word));
    let at_stop = bench.joint(0);
    for _ in 0..80 {
        bench.run(1, true);
        assert!((bench.joint(0) - at_stop).abs() < 0.06, "the arm went on");
    }
    let held = bench.joint(0);
    bench.run(50, true);
    assert!(
        (bench.joint(0) - held).abs() < 1e-3,
        "the arm does not hold still"
    );
}

#[test]
fn lost_feedback_stops_the_arm() {
    stops_in_time(LOSE_FEEDBACK, "cable");
}

#[test]
fn an_overload_stops_the_arm() {
    stops_in_time(OVERLOAD, "too hard");
}

#[test]
fn heat_stops_the_arm() {
    stops_in_time(HEAT, "hot");
}

#[test]
fn silence_of_the_core_stops_a_moving_arm() {
    let mut bench = Bench::ready();
    bench.goal("1", 0.6);
    bench.run(10, true);
    bench.run(7, false);
    assert_eq!(bench.guard.mode(), Mode::Stopped);
    assert!(bench.guard.reason().unwrap().contains("stopped answering"));
}

#[test]
fn silence_is_harmless_while_the_arm_is_still() {
    let mut bench = Bench::ready();
    bench.run(100, false);
    assert_eq!(bench.guard.mode(), Mode::Ready);
}

#[test]
fn a_far_goal_is_cut_to_one_step() {
    let mut bench = Bench::ready();
    bench.goal("1", 2.5);
    bench.run(150, true);
    assert!((bench.joint(0) - Limits::default().step).abs() < 1e-2);
}

#[test]
fn caps_can_be_lowered_but_not_raised() {
    let mut bench = Bench::ready();
    let motor = MotorId("1".into());
    let caps = |speed| Request::Caps {
        motor: motor.clone(),
        speed,
        torque: 9.0,
    };
    bench.ask(caps(50.0));
    bench.goal("1", 0.5);
    bench.run(15, true);
    assert!(bench.joint(0) <= Limits::default().speed * 0.3 + 1e-6);
    bench.ask(caps(0.1));
    let before = bench.joint(0);
    bench.run(10, true);
    assert!(bench.joint(0) - before < 0.06);
}

#[test]
fn a_broken_request_stops_the_arm() {
    for position in [f64::NAN, f64::INFINITY] {
        let mut bench = Bench::ready();
        bench.goal("1", position);
        assert_eq!(bench.guard.mode(), Mode::Stopped);
    }
    let mut bench = Bench::ready();
    bench.goal("no such motor", 0.1);
    assert_eq!(bench.guard.mode(), Mode::Stopped);
}

#[test]
fn a_stop_needs_a_new_confirmation() {
    let mut bench = Bench::ready();
    bench.ask(Request::Stop);
    bench.goal("1", 0.4);
    bench.run(50, true);
    assert!(bench.joint(0).abs() < 1e-2);
    bench.ask(Request::AreaIsClear);
    bench.goal("1", 0.4);
    bench.run(60, true);
    assert!((bench.joint(0) - 0.4).abs() < 1e-2);
}

/// The arm runs into its own mechanical stop.
#[test]
fn a_blocked_motor_stops_the_arm() {
    let mut bench = Bench::ready();
    for _ in 0..20 {
        bench.goal("5", 3.1);
        bench.run(20, true);
    }
    assert_eq!(bench.guard.mode(), Mode::Stopped);
}
