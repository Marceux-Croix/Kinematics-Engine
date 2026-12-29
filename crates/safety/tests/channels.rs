//! The safety rules for outputs and inputs.

use device::{DeviceError, InputBus, InputInfo, OutputBus, OutputInfo, Reading, conformance};
use safety::{
    Guard, GuardedBus, Limits,
    messages::{Mode, Request},
};
use sim::{Clock, HEATER, SimMotorBus, SimWorld, desktop_arm};
use std::{
    process::Command,
    sync::{Arc, Mutex},
    thread,
    time::Duration,
};

#[derive(Default)]
struct Bank {
    set: Vec<f64>,
    reading: Option<f64>,
}

#[derive(Clone, Default)]
struct Fake(Arc<Mutex<Bank>>);

impl OutputBus for Fake {
    fn outputs(&mut self) -> Result<Vec<OutputInfo>, DeviceError> {
        Ok(vec![OutputInfo {
            id: "pump".into(),
            quantity: "flow".into(),
            unit: "fraction".into(),
            range: [0.0, 0.5],
            safe: 0.1,
            rate: 10.0,
            delay: 0.0,
        }])
    }
    fn set_output(&mut self, _: &str, value: f64) -> Result<(), DeviceError> {
        self.0.lock().unwrap().set.push(value);
        Ok(())
    }
}

impl InputBus for Fake {
    fn inputs(&mut self) -> Result<Vec<InputInfo>, DeviceError> {
        Ok(vec![InputInfo {
            id: "pressure".into(),
            quantity: "pressure".into(),
            unit: "pascal".into(),
            range: [0.0, 100.0],
            rate: 1000.0,
            delay: 0.0,
        }])
    }
    fn read_input(&mut self, id: &str) -> Result<Reading, DeviceError> {
        Ok(Reading {
            id: id.into(),
            time: Duration::ZERO,
            value: self.0.lock().unwrap().reading.or(Some(50.0)),
        })
    }
}

fn bench() -> (Guard, Fake) {
    let world = SimWorld::new(desktop_arm(), Clock::manual());
    let fake = Fake::default();
    let guard = Guard::new(Box::new(SimMotorBus::new(world)), Limits::default())
        .unwrap()
        .with_channels(Box::new(fake.clone()), Box::new(fake.clone()))
        .unwrap();
    (guard, fake)
}

fn ms(time: u64) -> Duration {
    Duration::from_millis(time)
}

fn set(guard: &mut Guard, value: f64, now: u64) {
    let output = "pump".into();
    guard.obey(Request::Set { output, value }, ms(now));
}

fn last(fake: &Fake) -> f64 {
    *fake.0.lock().unwrap().set.last().unwrap()
}

#[test]
fn an_output_rests_until_the_area_is_clear() {
    let (mut guard, fake) = bench();
    assert_eq!(last(&fake), 0.1);
    set(&mut guard, 0.4, 0);
    assert_eq!(last(&fake), 0.1);
}

#[test]
fn a_value_is_cut_to_the_safe_range_and_sent_no_faster_than_the_rate() {
    let (mut guard, fake) = bench();
    guard.obey(Request::AreaIsClear, ms(0));
    set(&mut guard, 9.0, 0);
    assert_eq!(last(&fake), 0.5);
    set(&mut guard, -9.0, 20);
    guard.cycle(ms(40));
    assert_eq!(last(&fake), 0.5);
    set(&mut guard, -9.0, 100);
    assert_eq!(last(&fake), 0.0);
}

#[test]
fn a_stop_and_a_lost_program_put_every_output_at_rest() {
    let (mut guard, fake) = bench();
    guard.obey(Request::AreaIsClear, ms(0));
    set(&mut guard, 0.4, 0);
    guard.obey(Request::Stop, ms(1));
    assert_eq!(last(&fake), 0.1);

    guard.obey(Request::AreaIsClear, ms(200));
    set(&mut guard, 0.4, 200);
    assert_eq!(last(&fake), 0.4);
    guard.cycle(ms(280));
    assert_eq!(guard.mode(), Mode::Ready);
    guard.cycle(ms(320));
    assert_eq!(guard.mode(), Mode::Stopped);
    assert_eq!(last(&fake), 0.1);
}

#[test]
fn hand_guiding_puts_every_output_at_rest() {
    let (mut guard, fake) = bench();
    guard.obey(Request::AreaIsClear, ms(0));
    set(&mut guard, 0.4, 0);
    guard.obey(Request::Guide, ms(1));
    assert_eq!(guard.mode(), Mode::Guiding);
    assert_eq!(last(&fake), 0.1);
}

#[test]
fn a_wrong_value_stops_the_machine() {
    let (mut guard, fake) = bench();
    guard.obey(Request::AreaIsClear, ms(0));
    set(&mut guard, 0.4, 0);
    set(&mut guard, f64::NAN, 1);
    assert_eq!(guard.mode(), Mode::Stopped);
    assert_eq!(last(&fake), 0.1);
}

#[test]
fn a_reading_outside_its_range_stops_the_machine_the_second_time() {
    let (mut guard, fake) = bench();
    guard.obey(Request::AreaIsClear, ms(0));
    fake.0.lock().unwrap().reading = Some(200.0);
    guard.cycle(ms(2));
    assert_eq!(guard.mode(), Mode::Ready);
    guard.cycle(ms(4));
    assert_eq!(guard.mode(), Mode::Stopped);
    assert!(guard.reason().unwrap().contains("pressure"));
}

#[test]
fn outputs_and_inputs_work_through_the_safety_process() {
    let mut command = Command::new(env!("CARGO_BIN_EXE_safety-process"));
    command.args(["--motors", "sim:desktop"]);
    let mut bus = GuardedBus::start(command).unwrap();
    bus.area_is_clear().unwrap();
    let alive = bus.clone();
    let wait = |time: Duration| {
        for _ in 0..(time.as_millis() / 20).max(3) {
            thread::sleep(ms(20));
            alive.say_alive().unwrap();
        }
    };
    conformance::check_output_bus(&mut bus, wait);
    conformance::check_input_bus(&mut bus, wait);
    bus.set_output(HEATER, 7.0).unwrap();
    wait(ms(100));
    assert_eq!(bus.output_values(), [(HEATER.to_string(), 1.0)]);
    // Silence is a lost program.
    thread::sleep(ms(400));
    assert_eq!(bus.mode().0, Mode::Stopped);
    assert_eq!(bus.output_values(), [(HEATER.to_string(), 0.0)]);
}
