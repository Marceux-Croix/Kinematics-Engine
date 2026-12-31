use super::*;
use crate::{
    doubles::{DynamixelBank, FeetechBank, GrblBoard, SimLink, StepperBank, Trouble, search},
    link::Link,
};

const CYCLE: Duration = Duration::from_millis(20);

fn servos(positions: &[f64]) -> (Chain, SimLink) {
    let line = SimLink::new(FeetechBank::new(positions));
    let chain = search(&line).unwrap().unwrap();
    (chain, line)
}

/// Lets control cycles pass.
fn cycles(chain: &mut Chain, line: &SimLink, count: usize) {
    for _ in 0..count {
        line.wait(CYCLE);
        chain.refresh();
    }
}

#[test]
fn nothing_moves_when_the_motors_are_taken_over() {
    // Without the rules each of these motors would run to 0 at full speed.
    let positions = [0.4, 1.7, 3.0];
    let lines = [
        SimLink::new(FeetechBank::new(&positions)),
        SimLink::new(DynamixelBank::new(&positions, 3)),
        SimLink::new(DynamixelBank::new(&positions, 5)),
        SimLink::new(StepperBank::new(&positions)),
        SimLink::new(GrblBoard::new()),
    ];
    for (number, line) in lines.iter().enumerate() {
        let mut chain = search(line).unwrap().unwrap();
        cycles(&mut chain, line, 50);
        for motor in 0..3 {
            line.shaft(motor, |shaft| {
                assert!(shaft.on);
                assert!(shaft.traveled < 0.002, "line {number}: {}", shaft.traveled);
                let torque = shaft.torque_at_start.unwrap_or(0.0);
                assert!(torque <= FIRST_CAPS.1, "line {number}: {torque}");
            });
        }
        assert_eq!(line.permanent_writes(), 0);
    }
}

#[test]
fn a_motor_outside_its_range_gets_no_torque() {
    let mut bank = FeetechBank::new(&[1.0, 3.0]);
    bank.servos[1].registers[11..13].copy_from_slice(&1000u16.to_le_bytes());
    let line = SimLink::new(bank);
    let reason = search(&line).err().unwrap();
    assert!(reason.contains("motor 2 stands outside"), "{reason}");
    assert!(!line.shaft(0, |shaft| shaft.on) && !line.shaft(1, |shaft| shaft.on));
}

#[test]
fn goals_are_cut_to_the_range_and_the_speed_cap_holds() {
    let (mut chain, line) = servos(&[6.0]);
    chain.set_caps(0, 0.5, 0.5).unwrap();
    chain.set_goal(0, 100.0).unwrap();
    cycles(&mut chain, &line, 10);
    let place = line.shaft(0, |shaft| shaft.position);
    assert!(place > 6.05 && place < 6.12, "{place}");
    cycles(&mut chain, &line, 100);
    assert!(line.shaft(0, |shaft| shaft.position) <= chain.facts()[0].range[1] + 1e-9);
}

#[test]
fn a_lower_cap_slows_a_motor_on_its_way() {
    for mode in [3, 5] {
        let line = SimLink::new(DynamixelBank::new(&[1.0], mode));
        let mut chain = search(&line).unwrap().unwrap();
        chain.set_caps(0, 1.0, 0.5).unwrap();
        chain.set_goal(0, 3.0).unwrap();
        cycles(&mut chain, &line, 20);
        chain.set_caps(0, 0.1, 0.5).unwrap();
        cycles(&mut chain, &line, 5);
        let before = line.shaft(0, |shaft| shaft.position);
        cycles(&mut chain, &line, 50);
        let moved = line.shaft(0, |shaft| shaft.position) - before;
        assert!(moved > 0.05 && moved < 0.13, "mode {mode}: {moved}");
    }
}

#[test]
fn a_stepped_motor_that_comes_free_does_not_rush() {
    let line = SimLink::new(DynamixelBank::new(&[1.0], 5));
    let mut chain = search(&line).unwrap().unwrap();
    chain.set_caps(0, 0.5, 0.5).unwrap();
    line.shaft(0, |shaft| shaft.held = true);
    chain.set_goal(0, 3.0).unwrap();
    cycles(&mut chain, &line, 100);
    line.shaft(0, |shaft| shaft.held = false);
    line.wait(CYCLE);
    assert!(line.shaft(0, |shaft| shaft.position) <= 1.0 + LEAD + 1e-3);
}

#[test]
fn damaged_answers_never_become_a_position() {
    let banks: [fn() -> SimLink; 3] = [
        || SimLink::new(FeetechBank::new(&[1.0])),
        || SimLink::new(DynamixelBank::new(&[1.0], 3)),
        || SimLink::new(StepperBank::new(&[1.0])),
    ];
    for bank in banks {
        let line = bank();
        let mut chain = search(&line).unwrap().unwrap();
        let place = chain.read(0).unwrap().position;
        let troubles = [
            Trouble {
                damage: 1,
                ..Trouble::default()
            },
            Trouble {
                shorten: 1,
                ..Trouble::default()
            },
            Trouble {
                noise: vec![0xFF, 0xFF, 0x00, 0xFB, 1, 0x31, 9],
                ..Trouble::default()
            },
            Trouble {
                echo: true,
                ..Trouble::default()
            },
        ];
        for trouble in troubles {
            line.trouble(trouble.clone());
            for _ in 0..3 {
                cycles(&mut chain, &line, 1);
                let now = chain.read(0).unwrap().position;
                assert!((now - place).abs() < 1e-9, "{trouble:?}: {now}");
            }
        }
    }
}

#[test]
fn a_position_that_cannot_be_is_no_reading() {
    let (mut chain, line) = servos(&[1.0]);
    line.shaft(0, |shaft| shaft.position = 5.0);
    line.shaft(0, |shaft| shaft.goal = 5.0);
    chain.refresh();
    assert!((chain.read(0).unwrap().position - 1.0).abs() < 0.001);
    cycles(&mut chain, &line, 1);
    assert!(chain.read(0).is_err());
}

#[test]
fn a_lost_motor_is_told_in_bounded_time_and_the_others_go_on() {
    let (mut chain, line) = servos(&[1.0, 2.0, 3.0]);
    chain.refresh();
    line.shaft(1, |shaft| shaft.gone = true);
    let start = line.now();
    line.wait(CYCLE);
    chain.refresh();
    line.wait(CYCLE);
    chain.refresh();
    let time = line.now() - start - 2 * CYCLE;
    println!("two refreshes with a lost motor take {time:?}");
    assert!(time < Duration::from_millis(45), "{time:?}");
    assert!(matches!(chain.read(1), Err(DeviceError::Lost(_))));
    assert!(matches!(chain.set_goal(1, 1.0), Err(DeviceError::Lost(_))));
    assert!(chain.read(0).is_ok() && chain.read(2).is_ok());
    // Later cycles do not wait for it, except for a try now and then.
    let start = line.now();
    cycles(&mut chain, &line, 50);
    let extra = line.now() - start - 50 * CYCLE;
    assert!(extra < Duration::from_millis(120), "{extra:?}");
}

#[test]
fn a_motor_that_comes_back_holds_where_it_is() {
    let (mut chain, line) = servos(&[1.0, 2.0]);
    chain.set_goal(0, 3.0).unwrap();
    cycles(&mut chain, &line, 3);
    // Its power goes off, and someone turns it.
    line.shaft(0, |shaft| (shaft.gone, shaft.on) = (true, false));
    cycles(&mut chain, &line, 3);
    assert!(chain.read(0).is_err());
    line.shaft(0, |shaft| (shaft.gone, shaft.position) = (false, 1.5));
    cycles(&mut chain, &line, 60);
    assert!((chain.read(0).unwrap().position - 1.5).abs() < 0.001);
    line.shaft(0, |shaft| {
        assert!(shaft.on && (shaft.position - 1.5).abs() < 0.001)
    });
}

#[test]
fn a_motor_that_forgot_its_turns_stays_lost() {
    let line = SimLink::new(DynamixelBank::new(&[3.0], 4));
    let mut chain = search(&line).unwrap().unwrap();
    line.shaft(0, |shaft| (shaft.on, shaft.position) = (false, 0.0));
    cycles(&mut chain, &line, 100);
    let error = chain.read(0).unwrap_err().to_string();
    assert!(error.contains("forgot its position"), "{error}");
    assert!(!line.shaft(0, |shaft| shaft.on));
}

#[test]
fn a_motor_whose_line_was_broken_goes_on_with_its_count() {
    let line = SimLink::new(DynamixelBank::new(&[30.0], 4));
    let mut chain = search(&line).unwrap().unwrap();
    line.shaft(0, |shaft| shaft.gone = true);
    cycles(&mut chain, &line, 5);
    assert!(chain.read(0).is_err());
    line.shaft(0, |shaft| shaft.gone = false);
    cycles(&mut chain, &line, 60);
    assert!((chain.read(0).unwrap().position - 30.0).abs() < 0.002);
}

#[test]
fn a_line_that_is_too_slow_for_its_motors_is_refused() {
    let mut bank = DynamixelBank::new(&[1.0; 16], 3);
    bank.baud = Some(57_600);
    let line = SimLink::new(bank);
    let reason = search(&line).err().unwrap();
    assert!(reason.contains("line speed"), "{reason}");
    assert!(!line.shaft(0, |shaft| shaft.on));
}

#[test]
fn a_pulled_plug_loses_every_motor_at_once() {
    let (mut chain, line) = servos(&[1.0, 2.0]);
    line.trouble(Trouble {
        unplugged: true,
        ..Trouble::default()
    });
    chain.refresh();
    for motor in 0..2 {
        assert!(matches!(chain.read(motor), Err(DeviceError::Lost(_))));
        assert!(matches!(
            chain.set_caps(motor, 0.1, 0.1),
            Err(DeviceError::Lost(_))
        ));
    }
}

#[test]
fn torque_that_comes_on_again_holds_the_new_place() {
    let (mut chain, line) = servos(&[1.0]);
    chain.set_torque(0, false).unwrap();
    chain.set_goal(0, 3.0).unwrap();
    line.shaft(0, |shaft| shaft.position = 1.1);
    chain.set_torque(0, true).unwrap();
    cycles(&mut chain, &line, 20);
    assert!((line.shaft(0, |shaft| shaft.position) - 1.1).abs() < 0.002);
}

#[test]
fn a_motor_that_runs_off_after_its_torque_came_on_is_let_go() {
    let (mut chain, line) = servos(&[1.0, 2.0]);
    // It confirmed the goal, but goes elsewhere.
    line.shaft(0, |shaft| shaft.goal = 3.0);
    cycles(&mut chain, &line, 100);
    let error = chain.read(0).unwrap_err().to_string();
    assert!(error.contains("moved when its torque came on"), "{error}");
    line.shaft(0, |shaft| {
        assert!(!shaft.on && shaft.traveled < 0.15, "{}", shaft.traveled);
    });
    assert!(line.shaft(1, |shaft| shaft.on));
}

#[test]
fn a_motor_that_holds_may_be_pushed_later() {
    let (mut chain, line) = servos(&[1.0]);
    cycles(&mut chain, &line, 60);
    line.shaft(0, |shaft| shaft.goal = 1.3);
    cycles(&mut chain, &line, 100);
    assert!(chain.read(0).is_ok() && line.shaft(0, |shaft| shaft.on));
}

/// One line of each kind, with the first motor at 1 radian where the kind allows it.
fn one_of_each() -> [SimLink; 5] {
    [
        SimLink::new(FeetechBank::new(&[1.0])),
        SimLink::new(DynamixelBank::new(&[1.0], 3)),
        SimLink::new(DynamixelBank::new(&[1.0], 5)),
        SimLink::new(StepperBank::new(&[1.0])),
        SimLink::new(GrblBoard::new()),
    ]
}

#[test]
fn a_motor_does_not_run_on_when_the_program_is_killed() {
    for (number, line) in one_of_each().iter().enumerate() {
        for speed in [0.5, 0.2] {
            let mut chain = search(line).unwrap().unwrap();
            chain.set_caps(0, speed, 0.5).unwrap();
            chain.refresh();
            let start = chain.read(0).unwrap().position;
            chain.set_goal(0, start + 0.6).unwrap();
            cycles(&mut chain, line, 15);
            let before = line.shaft(0, |shaft| shaft.position);
            // Nothing is sent from now on, not even by `drop`.
            std::mem::forget(chain);
            line.wait(Duration::from_secs(5));
            let ran = line.shaft(0, |shaft| shaft.position) - before;
            // The motor that cannot keep its cap exactly may lag by `LEAD`.
            let most = (speed * 0.2_f64).max(LEAD) + 0.005;
            assert!(ran <= most, "line {number} at {speed}: {ran}");
            println!("line {number} at {speed} rad/s runs on for {ran:.3} rad");
        }
    }
}

#[test]
fn a_far_goal_is_reached_at_an_even_speed() {
    for (number, line) in one_of_each().iter().enumerate() {
        let mut chain = search(line).unwrap().unwrap();
        chain.set_caps(0, 0.5, 0.5).unwrap();
        chain.refresh();
        let goal = chain.read(0).unwrap().position + 0.6;
        chain.set_goal(0, goal).unwrap();
        cycles(&mut chain, line, 5);
        let mut last = line.shaft(0, |shaft| shaft.position);
        let mut speeds = vec![];
        while goal - last > 0.03 {
            let start = line.now();
            cycles(&mut chain, line, 1);
            let now = line.shaft(0, |shaft| shaft.position);
            speeds.push((now - last) / (line.now() - start).as_secs_f64());
            last = now;
        }
        let slowest = speeds.iter().copied().fold(f64::INFINITY, f64::min);
        let fastest = speeds.iter().copied().fold(0.0, f64::max);
        println!("line {number}: {slowest:.3} to {fastest:.3} rad/s");
        assert!(fastest < 0.56 && slowest > 0.35, "line {number}");
        cycles(&mut chain, line, 60);
        let place = line.shaft(0, |shaft| shaft.position);
        assert!((place - goal).abs() < 0.002, "line {number}: {place}");
    }
}

#[test]
fn a_loaded_motor_gets_to_its_goal_at_a_low_speed_cap() {
    let (mut chain, line) = servos(&[1.0]);
    line.shaft(0, |shaft| shaft.sag = 0.06);
    chain.set_caps(0, 0.05, 0.5).unwrap();
    chain.set_goal(0, 1.2).unwrap();
    cycles(&mut chain, &line, 400);
    let goal = line.shaft(0, |shaft| shaft.goal);
    assert!((goal - 1.2).abs() < 0.001, "{goal}");
}

#[test]
fn a_dip_of_the_power_between_two_answers_costs_no_cap() {
    for on in [true, false] {
        for bank in 0..2 {
            let line = match bank {
                0 => SimLink::new(FeetechBank::new(&[1.0, 2.0])),
                _ => SimLink::new(DynamixelBank::new(&[1.0, 2.0], 3)),
            };
            let mut chain = search(&line).unwrap().unwrap();
            chain.set_caps(0, 0.3, 0.5).unwrap();
            chain.set_goal(0, 3.0).unwrap();
            cycles(&mut chain, &line, 5);
            line.shaft(0, |shaft| shaft.gone = true);
            cycles(&mut chain, &line, 1);
            line.shaft(0, |shaft| (shaft.gone, shaft.dip) = (false, Some(on)));
            for cycle in 0..30 {
                let (start, before) = (line.now(), line.shaft(0, |shaft| shaft.position));
                chain.set_goal(0, 3.0).unwrap();
                cycles(&mut chain, &line, 1);
                let moved = line.shaft(0, |shaft| shaft.position) - before;
                let mut most = 0.31 * (line.now() - start).as_secs_f64();
                if cycle == 0 {
                    // Before the program can know of it, a motor whose torque is on again goes to
                    // the last goal that it got.
                    most = 0.07;
                }
                assert!(moved <= most, "bank {bank}, torque {on}: {moved}");
            }
            let speed = line.shaft(0, |shaft| shaft.speed);
            assert!(speed <= 0.3 && line.shaft(0, |shaft| shaft.on), "{speed}");
            assert!(line.shaft(0, |shaft| shaft.position) > 1.1, "it goes on");
        }
    }
}

#[test]
fn a_cycle_stays_short_when_all_motors_missed_an_answer() {
    let (mut chain, line) = servos(&[1.0; 16]);
    chain.refresh();
    let gone = |all: bool| (0..16).for_each(|n| line.shaft(n, |shaft| shaft.gone = all));
    gone(true);
    cycles(&mut chain, &line, 1);
    gone(false);
    let mut longest = Duration::ZERO;
    let mut count = 0;
    while chain.motors.iter().any(|motor| motor.doubted) {
        line.wait(CYCLE);
        let start = line.now();
        chain.refresh();
        longest = longest.max(line.now() - start);
        count += 1;
        assert!(count < 12, "it takes too many cycles");
    }
    println!("16 checks take {count} cycles, the longest {longest:?}");
    assert!(longest < Duration::from_millis(20), "{longest:?}");
}
