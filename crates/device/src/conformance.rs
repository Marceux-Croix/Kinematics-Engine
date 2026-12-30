//! Checks that every backend must pass, simulated or real. A check panics on the first rule that
//! the backend breaks.
//!
//! Each check takes `wait`, a function that lets a given time pass: a simulated backend advances
//! its own clock, a real backend sleeps.

mod io;

pub use io::{check_input_bus, check_output_bus};

use crate::{Camera, DeviceError, MotorBus, MotorId, MotorInfo, MotorState};
use std::time::Duration;

// Time between two reads of a motor.
const STEP: Duration = Duration::from_millis(20);

/// Checks the motors. It MOVES each motor that reports its position by 0.03 radians and back.
///
/// It checks that `scan` is stable, that an unknown motor and a goal that is not a number are
/// refused, that time advances, that the goal is reached within 0.01 radians and that a speed cap
/// of 0.5 radians per second holds (with room up to 0.75). Load and power must be numbers when they
/// are given.
pub fn check_motor_bus(bus: &mut dyn MotorBus, mut wait: impl FnMut(Duration)) {
    let motors = bus.scan().expect("scan");
    assert!(!motors.is_empty(), "scan found no motors");
    assert_eq!(
        motors,
        bus.scan().expect("second scan"),
        "scan is not stable"
    );

    let absent = MotorId("no such motor".into());
    assert_eq!(
        bus.read(&absent),
        Err(DeviceError::UnknownMotor(absent.0.clone()))
    );

    for motor in motors.iter().filter(|motor| motor.reports_position) {
        let id = &motor.id;
        assert!(
            motor.range[0] < motor.range[1],
            "motor {id} has an empty range"
        );
        assert!(
            matches!(bus.set_goal(id, f64::NAN), Err(DeviceError::InvalidGoal(_))),
            "motor {id} accepted a goal that is not a number"
        );

        let first = bus.read(id).expect("read");
        let began = first.time;
        let start = first.position.expect("position");
        let middle = (motor.range[0] + motor.range[1]) / 2.0;
        let goal = start + 0.03_f64.copysign(middle - start);

        bus.set_torque(id, true).expect("torque on");
        bus.set_caps(id, 0.5, 0.5).expect("caps");
        bus.set_goal(id, goal).expect("goal");
        let mut fastest: f64 = 0.0;
        let mut before = first;
        for _ in 0..100 {
            wait(STEP);
            let now = bus.read(id).expect("read");
            check_effort(motor, &now);
            assert!(now.time >= before.time, "motor {id} time goes backward");
            // Two reads may see the same reading when the device is slower.
            let passed = (now.time - before.time).as_secs_f64();
            if passed > 0.0 {
                let moved = now.position.expect("position") - before.position.expect("position");
                fastest = fastest.max(moved.abs() / passed);
            }
            before = now;
        }
        assert!(before.time > began, "motor {id} time does not advance");
        let reached = before.position.expect("position");
        assert!((reached - goal).abs() < 0.01, "motor {id} missed its goal");
        assert!(fastest < 0.75, "motor {id} ignored its speed cap");

        bus.set_goal(id, start).expect("return");
        (0..100).for_each(|_| wait(STEP));
    }
}

/// The load and the power are optional. A motor that says that it reports its load must give it,
/// and a value that is given must be a number.
fn check_effort(motor: &MotorInfo, state: &MotorState) {
    let id = &motor.id;
    assert!(
        !motor.reports_load || state.load.is_some(),
        "motor {id} gives no load but says that it does"
    );
    for value in [state.load, state.power_watts].into_iter().flatten() {
        assert!(
            value.is_finite(),
            "motor {id} reads a value that is not a number"
        );
    }
}

/// Takes two pictures, 100 ms apart, and checks their size, their number of bytes and that time
/// advances.
pub fn check_camera(camera: &mut dyn Camera, mut wait: impl FnMut(Duration)) {
    let info = camera.info();
    let first = camera.capture().expect("first picture");
    wait(Duration::from_millis(100));
    let second = camera.capture().expect("second picture");
    for frame in [&first, &second] {
        assert_eq!((frame.width, frame.height), (info.width, info.height));
        assert_eq!(frame.rgb.len() as u32, info.width * info.height * 3);
    }
    assert!(second.time > first.time, "picture time does not advance");
}
