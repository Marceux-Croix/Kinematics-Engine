//! The safety rules with motors on a serial line. The devices are simulated byte by byte.

use device::{MotorBus, MotorId};
use safety::{
    Guard, Limits,
    messages::{Mode, Request},
};
use std::time::Duration;
use usb_motors::{
    UsbMotorBus,
    doubles::{FeetechBank, GrblBoard, SimLink, search},
    link::Link,
};

const CYCLE: Duration = Duration::from_millis(20);

struct Bench {
    guard: Guard,
    line: SimLink,
    motor: MotorId,
}

impl Bench {
    /// A guard that is ready, with the motors on this line.
    fn ready(line: SimLink) -> Self {
        let chain = search(&line).unwrap().unwrap();
        let mut bus = UsbMotorBus::new(vec![("port".into(), chain)]);
        let motor = bus.scan().unwrap()[0].id.clone();
        let guard = Guard::new(Box::new(bus), Limits::real_motors()).unwrap();
        let mut bench = Self { guard, line, motor };
        bench.ask(Request::AreaIsClear);
        bench
    }

    fn ask(&mut self, request: Request) {
        self.guard.obey(request, self.line.now());
    }

    /// Sends a goal in each cycle. Returns the first cycle after which the machine is stopped.
    fn stream(&mut self, cycles: u32, goal: impl Fn(u32) -> f64) -> Option<u32> {
        (0..cycles).find(|cycle| {
            self.ask(Request::Goal {
                motor: self.motor.clone(),
                position: goal(*cycle),
            });
            self.line.wait(CYCLE);
            self.guard.cycle(self.line.now());
            self.guard.mode() == Mode::Stopped
        })
    }

    fn place(&self) -> f64 {
        self.line.shaft(0, |shaft| shaft.position)
    }
}

#[test]
fn an_open_loop_stepper_moves_slowly_and_is_not_taken_for_blocked() {
    let mut bench = Bench::ready(SimLink::new(GrblBoard::new()));
    assert_eq!(bench.stream(50, |_| 2.0), None);
    let place = bench.place();
    assert!(place > 0.2 && place < 0.31, "{place} radians in 1 second");
    let turns = |cycle: u32| if cycle % 60 < 30 { 0.6 } else { -0.6 };
    assert_eq!(bench.stream(300, turns), None);
    for speed in [0.1, 0.05] {
        bench.ask(Request::Caps {
            motor: bench.motor.clone(),
            speed,
            torque: 0.5,
        });
        assert_eq!(bench.stream(200, |_| 1.0), None, "at {speed}");
        assert_eq!(bench.stream(200, |_| -1.0), None, "back at {speed}");
    }
}

#[test]
fn a_controller_that_sends_no_steps_stops_the_machine() {
    let mut bench = Bench::ready(SimLink::new(GrblBoard::new()));
    assert_eq!(bench.stream(20, |_| 1.0), None);
    // Only the count can be seen. It stands still here because no steps are sent.
    bench.line.shaft(0, |shaft| shaft.held = true);
    assert!(bench.stream(60, |_| 1.0).is_some_and(|cycle| cycle < 40));
}

#[test]
fn a_motor_that_counts_its_steps_is_not_guided_by_hand() {
    let mut bench = Bench::ready(SimLink::new(GrblBoard::new()));
    bench.ask(Request::Guide);
    assert_eq!(bench.guard.mode(), Mode::Stopped);
    assert!(bench.guard.reason().unwrap().contains("counts its steps"));
}

#[test]
fn a_blocked_servo_and_a_pulled_cable_stop_the_machine() {
    let mut bench = Bench::ready(SimLink::new(FeetechBank::new(&[1.0, 2.0])));
    assert_eq!(bench.stream(20, |_| 2.0), None);
    bench.line.shaft(0, |shaft| shaft.held = true);
    assert!(bench.stream(40, |_| 2.0).is_some());
    let mut bench = Bench::ready(SimLink::new(FeetechBank::new(&[1.0, 2.0])));
    bench.line.shaft(1, |shaft| shaft.gone = true);
    let start = bench.line.now();
    let cycle = bench.stream(40, |_| 1.0).expect("a stop");
    assert!(cycle <= 4, "{cycle}");
    let time = bench.line.now() - start;
    println!("the machine stops {time:?} after the cable is pulled");
    assert!(time < Duration::from_millis(250), "{time:?}");
    // The other motor holds.
    let place = bench.place();
    bench.line.wait(Duration::from_secs(1));
    assert!(bench.line.shaft(0, |shaft| shaft.on) && (bench.place() - place).abs() < 0.002);
}

/// The whole way of `--motors usb:<port>`, with the real safety process and a pseudo-terminal that
/// the test makes. No port of the computer is opened.
#[cfg(unix)]
#[test]
fn the_safety_process_finds_and_moves_the_motors_of_a_port() {
    use device::conformance;
    use safety::GuardedBus;
    use std::{process::Command, thread};
    use usb_motors::doubles::Terminal;

    let mut bank = FeetechBank::new(&[1.0, 2.0]);
    bank.baud = None;
    let terminal = Terminal::new(bank).unwrap();
    let mut command = Command::new(env!("CARGO_BIN_EXE_safety-process"));
    command.args(["--motors", &format!("usb:{}", terminal.path().display())]);
    let mut bus = GuardedBus::start(command).unwrap();
    let ids: Vec<_> = bus.scan().unwrap().into_iter().map(|m| m.id.0).collect();
    assert!(ids[0].ends_with("/1") && ids[1].ends_with("/2"), "{ids:?}");
    // Nothing has moved before a person confirmed that the area is clear.
    assert!(terminal.shaft(0, |shaft| shaft.on && shaft.traveled < 0.002));
    bus.area_is_clear().unwrap();
    let alive = bus.clone();
    conformance::check_motor_bus(&mut bus, |time| {
        thread::sleep(time);
        alive.say_alive().unwrap();
    });
    assert_eq!(bus.mode(), (Mode::Ready, None));
    drop((bus, alive));
    assert!(terminal.shaft(0, |shaft| shaft.on), "it lets go at the end");
    assert_eq!(terminal.permanent_writes(), 0);
}

#[test]
fn a_stop_reaches_the_last_motor_as_soon_as_the_first() {
    let places: Vec<f64> = (0..16).map(|n| 0.5 + 0.2 * f64::from(n)).collect();
    let line = SimLink::new(FeetechBank::new(&places));
    let chain = search(&line).unwrap().unwrap();
    let mut bus = UsbMotorBus::new(vec![("port".into(), chain)]);
    let motors = bus.scan().unwrap();
    let mut guard = Guard::new(Box::new(bus), Limits::real_motors()).unwrap();
    guard.obey(Request::AreaIsClear, line.now());
    // An adapter that holds each answer back, as those with an FTDI chip do.
    line.set_latency(Duration::from_millis(16));
    for (motor, place) in motors.iter().zip(&places) {
        let (motor, position) = (motor.id.clone(), place + 0.5);
        guard.obey(Request::Goal { motor, position }, line.now());
    }
    for _ in 0..10 {
        guard.obey(Request::Alive, line.now());
        line.wait(CYCLE);
        guard.cycle(line.now());
    }
    assert_eq!(guard.mode(), Mode::Ready);
    let before: Vec<f64> = (0..16).map(|n| line.shaft(n, |s| s.position)).collect();
    guard.obey(Request::Stop, line.now());
    for (motor, before) in before.iter().enumerate() {
        let moved = line.shaft(motor, |shaft| shaft.position) - before;
        assert!(moved < 0.03, "motor {motor} went on for {moved} radians");
    }
}

#[test]
fn a_stop_cancels_the_steps_that_a_motion_controller_still_has() {
    let mut bench = Bench::ready(SimLink::new(GrblBoard::new()));
    assert_eq!(bench.stream(30, |_| 1.0), None);
    let before = bench.place();
    bench.ask(Request::Stop);
    for _ in 0..50 {
        bench.line.wait(CYCLE);
        bench.guard.cycle(bench.line.now());
    }
    let moved = (bench.place() - before).abs();
    assert!(moved < 0.002, "{moved}");
    // It can go on after a new confirmation.
    bench.ask(Request::AreaIsClear);
    let place = bench.place();
    assert_eq!(bench.stream(30, |_| place + 0.1), None);
    assert!((bench.place() - place - 0.1).abs() < 0.01);
}

#[test]
fn a_far_goal_is_not_taken_for_a_block() {
    for speed in [0.5, 0.03] {
        let mut bench = Bench::ready(SimLink::new(FeetechBank::new(&[1.0])));
        bench.ask(Request::Caps {
            motor: bench.motor.clone(),
            speed,
            torque: 0.5,
        });
        assert_eq!(bench.stream(200, |_| 3.0), None, "at {speed}");
        assert_eq!(bench.stream(200, |_| 0.2), None, "back at {speed}");
    }
}

#[test]
fn an_impossible_number_of_steps_is_refused() {
    let output = std::process::Command::new(env!("CARGO_BIN_EXE_safety-process"))
        .args(["--motors", "sim:desktop", "--steps-per-turn", "16"])
        .output()
        .unwrap();
    assert!(!output.status.success());
    let error = String::from_utf8(output.stderr).unwrap();
    assert!(error.contains("usually 200"), "{error}");
}
