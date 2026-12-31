use super::*;
use crate::{
    doubles::{DynamixelBank, FeetechBank, GrblBoard, SimLink, StepperBank, search},
    link::Link,
};
use device::conformance::check_motor_bus;
use std::time::Duration;

fn join(lines: &[(&str, &SimLink)]) -> UsbMotorBus {
    let open = |line: &SimLink| search(line).unwrap().unwrap();
    let ports = lines
        .iter()
        .map(|(name, line)| (name.to_string(), open(line)));
    UsbMotorBus::new(ports.collect())
}

fn check(line: SimLink) {
    let mut bus = join(&[("port", &line)]);
    check_motor_bus(&mut bus, |time| line.wait(time));
    assert_eq!(line.permanent_writes(), 0);
}

#[test]
fn feetech_servos_pass_the_shared_checks() {
    check(SimLink::new(FeetechBank::new(&[1.0, 3.0, 6.2])));
}

#[test]
fn dynamixel_servos_pass_the_shared_checks() {
    check(SimLink::new(DynamixelBank::new(&[1.0, 3.0, 6.2], 3)));
    check(SimLink::new(DynamixelBank::new(&[1.0, -30.0], 5)));
}

#[test]
fn closed_loop_steppers_pass_the_shared_checks() {
    check(SimLink::new(StepperBank::new(&[1.0, -20.0])));
}

#[test]
fn open_loop_steppers_pass_the_shared_checks() {
    check(SimLink::new(GrblBoard::new()));
}

#[test]
fn two_ports_with_two_protocols_and_equal_addresses_make_one_machine() {
    let arm = SimLink::new(FeetechBank::new(&[1.0, 2.0]));
    let hand = SimLink::new(DynamixelBank::new(&[3.0, 4.0], 3));
    let mut bus = join(&[("a", &arm), ("b", &hand)]);
    let ids: Vec<_> = bus.scan().unwrap().into_iter().map(|m| m.id.0).collect();
    assert_eq!(ids, ["a/1", "a/2", "b/1", "b/2"]);
    bus.set_goal(&MotorId("b/1".into()), 3.02).unwrap();
    for _ in 0..50 {
        arm.wait(Duration::from_millis(20));
        hand.wait(Duration::from_millis(20));
        for (id, place) in ids.iter().zip([1.0, 2.0, 3.0, 4.0]) {
            let state = bus.read(&MotorId(id.clone())).unwrap();
            assert!((state.position.unwrap() - place).abs() < 0.03, "{id}");
        }
    }
    assert!((hand.shaft(0, |shaft| shaft.position) - 3.02).abs() < 0.002);
    assert!(arm.shaft(0, |shaft| shaft.traveled) < 0.002);
}

/// Returns the longest time that a control cycle needs: one goal for each motor, then one reading
/// of each, as the safety process does it.
fn cycle_time(line: &SimLink, latency_ms: u64) -> f64 {
    let mut bus = join(&[("port", line)]);
    line.set_latency(Duration::from_millis(latency_ms));
    let motors = bus.scan().unwrap();
    let mut longest = Duration::ZERO;
    for cycle in 0..20 {
        line.wait(Duration::from_millis(20));
        let start = line.now();
        for motor in &motors {
            let here = bus.read(&motor.id).unwrap().position.unwrap();
            bus.set_goal(&motor.id, here + if cycle % 2 == 0 { 0.3 } else { -0.3 })
                .unwrap();
        }
        for motor in &motors {
            bus.read(&motor.id).unwrap();
        }
        longest = longest.max(line.now() - start);
    }
    longest.as_secs_f64() * 1000.0
}

#[test]
fn sixteen_servos_fit_in_a_control_cycle() {
    let places: Vec<f64> = (0..16).map(|n| 0.5 + 0.3 * f64::from(n)).collect();
    for baud in [1_000_000, 500_000, 250_000, 115_200] {
        let mut bank = FeetechBank::new(&places);
        bank.baud = Some(baud);
        let time = cycle_time(&SimLink::new(bank), 1);
        println!("16 Feetech at {baud}: {time:.1} ms");
        assert!(baud < 1_000_000 || time < 20.0);
    }
    for (baud, latency) in [(4_000_000, 1), (1_000_000, 1), (1_000_000, 16)] {
        let mut bank = DynamixelBank::new(&places, 3);
        bank.baud = Some(baud);
        let time = cycle_time(&SimLink::new(bank), latency);
        println!("16 Dynamixel at {baud}, adapter {latency} ms: {time:.1} ms");
        assert!(baud < 1_000_000 || latency > 1 || time < 20.0);
    }
    for (count, baud) in [
        (1, 38_400),
        (3, 38_400),
        (6, 115_200),
        (12, 115_200),
        (12, 256_000),
    ] {
        let mut bank = StepperBank::new(&places[..count]);
        bank.baud = Some(baud);
        let time = cycle_time(&SimLink::new(bank), 1);
        println!("{count} MKS at {baud}: {time:.1} ms");
    }
    let time = cycle_time(&SimLink::new(GrblBoard::new()), 1);
    println!("3 GRBL axes: {time:.1} ms");
    assert!(time < 20.0);
}

/// The one test that goes through a serial port of the system. It opens only the pseudo-terminal
/// that it has just made.
#[cfg(unix)]
#[test]
fn a_port_of_the_system_works_like_the_simulated_line() {
    let mut bank = FeetechBank::new(&[1.0, 2.0]);
    bank.baud = None;
    let terminal = crate::doubles::Terminal::new(bank).unwrap();
    let mut bus = crate::open(terminal.path().to_str().unwrap(), None).unwrap();
    let motors = bus.scan().unwrap();
    assert_eq!(motors.len(), 2);
    bus.set_caps(&motors[1].id, 0.5, 0.5).unwrap();
    bus.set_goal(&motors[1].id, 2.05).unwrap();
    std::thread::sleep(Duration::from_millis(400));
    let place = bus.read(&motors[1].id).unwrap().position.unwrap();
    assert!((place - 2.05).abs() < 0.01, "{place}");
    drop(bus);
    assert!(terminal.shaft(1, |shaft| shaft.on), "it lets go at the end");
    assert!(terminal.shaft(0, |shaft| shaft.traveled) < 0.002);
    assert_eq!(terminal.permanent_writes(), 0);
}

/// Two programs that send goals to the same motors would make them jump to and fro.
#[cfg(unix)]
#[test]
fn a_port_in_use_is_not_opened_a_second_time() {
    let mut bank = FeetechBank::new(&[1.0]);
    bank.baud = None;
    let terminal = crate::doubles::Terminal::new(bank).unwrap();
    let port = terminal.path().to_str().unwrap();
    let bus = crate::open(port, None).unwrap();
    assert!(crate::open(port, None).is_err());
    drop(bus);
}
