//! Checks that every backend must pass, simulated or real. They panic on the
//! first broken promise. `wait` lets a simulated backend advance its own clock;
//! a real backend sleeps.

mod io;

pub use io::{check_input_bus, check_output_bus};

use crate::{Camera, DeviceError, MotorBus, MotorId};
use std::time::Duration;

const STEP: Duration = Duration::from_millis(20);

/// Moves each motor by a small amount and returns it to where it was.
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
