use super::*;
use crate::doubles::{GrblBoard, SimLink};

fn look(change: impl FnOnce(&mut GrblBoard)) -> (Result<Option<Found>, String>, SimLink) {
    let mut board = GrblBoard::new();
    change(&mut board);
    let line = SimLink::new(board);
    let mut link: Box<dyn Link> = Box::new(line.clone());
    (find(&mut link, StepsPerTurn::new(3200).ok()), line)
}

fn open(change: impl FnOnce(&mut GrblBoard)) -> (Grbl, SimLink) {
    let (found, line) = look(change);
    let found = found.unwrap().unwrap();
    (found.open(Box::new(line.clone())).unwrap(), line)
}

#[test]
fn the_facts_come_from_the_settings() {
    let (found, _) = look(|board| board.settings = vec![(20, 1.0), (100, 160.0)]);
    let facts = found.unwrap().unwrap().facts;
    assert_eq!(facts.len(), 3);
    assert!(
        facts
            .iter()
            .all(|axis| axis.counts_position && !axis.reports_load)
    );
    // 200 mm of 160 steps are 10 turns of 3200 steps.
    assert!((facts[0].range[0] + 10.0 * TAU).abs() < 1e-9 && facts[0].range[1] == 0.0);
    // 3000 mm for each minute of 80 steps are 1.25 turns for each second.
    assert!((facts[1].max_speed - 1.25 * TAU).abs() < 1e-9);
}

#[test]
fn a_controller_that_lets_go_or_is_locked_is_refused() {
    let reason = |change: fn(&mut GrblBoard)| look(change).0.err().expect("a refusal");
    assert!(reason(|board| board.settings = vec![(1, 25.0)]).contains("$1=255"));
    assert!(reason(|board| board.settings = vec![(13, 1.0)]).contains("inches"));
    assert!(reason(|board| board.state = "Alarm").contains("Alarm"));
}

#[test]
fn work_positions_wait_for_their_offset() {
    let (motors, _) = open(|board| board.work_offset = Some(5.0));
    let place = motors.place().unwrap();
    assert!(place.iter().all(|axis| axis.abs() < 1e-6), "{place:?}");
}

#[test]
fn axes_that_move_together_each_keep_their_cap() {
    let (mut motors, line) = open(|_| {});
    for (axis, speed) in [(0, 0.3), (1, 0.2)] {
        let caps = Caps {
            speed,
            torque: 0.5,
            goal: 0.0,
        };
        motors.set_caps(axis, caps).unwrap();
    }
    motors.send_goals(&[(0, 0.1), (1, -0.1)]).unwrap();
    line.wait(Duration::from_millis(100));
    let speeds = [0, 1].map(|axis| line.shaft(axis, |shaft| shaft.speed));
    assert!((speeds[1] - 0.2).abs() < 0.001, "{speeds:?}");
    assert!((speeds[0] - 0.2).abs() < 0.001, "{speeds:?}");
    line.wait(Duration::from_millis(500));
    assert!((line.shaft(1, |shaft| shaft.position) + 0.1).abs() < 0.001);
}

#[test]
fn a_restart_of_the_controller_ends_the_link() {
    let (mut motors, _) = open(|_| {});
    motors.partial = b"\r\nGrbl 1.1h ['$' for help]\r\n<Idle|MPos:0,0,0>\r\n".to_vec();
    motors.asked = None;
    assert!(
        motors
            .read(&[0])
            .unwrap_err()
            .0
            .contains("forgot its position")
    );
}

#[test]
fn a_driver_with_full_steps_keeps_the_speed_cap() {
    let line = SimLink::new(GrblBoard::new());
    let mut link: Box<dyn Link> = Box::new(line.clone());
    let found = find(&mut link, StepsPerTurn::new(200).ok())
        .unwrap()
        .unwrap();
    let mut motors = found.open(link).unwrap();
    let caps = Caps {
        speed: 0.3,
        torque: 0.5,
        goal: 0.0,
    };
    motors.set_caps(0, caps).unwrap();
    motors.send_goals(&[(0, 1.0)]).unwrap();
    line.wait(Duration::from_millis(100));
    // The simulated board counts 3200 steps for each turn, so its motor turns 16 times less.
    let speed = line.shaft(0, |shaft| shaft.speed) * 16.0;
    assert!((speed - 0.3).abs() < 0.001, "{speed}");
}

/// Sends a jog of 1 radian, and returns the controller and its line while the motor is on its way.
fn on_the_way(wait: u64) -> (Grbl, SimLink) {
    let (mut motors, line) = open(|_| {});
    let caps = Caps {
        speed: 0.3,
        torque: 0.5,
        goal: 0.0,
    };
    motors.set_caps(0, caps).unwrap();
    motors.send_goals(&[(0, 1.0)]).unwrap();
    line.wait(Duration::from_millis(wait));
    (motors, line)
}

#[test]
fn a_halt_cancels_the_jog_and_the_next_goal_starts_from_there() {
    let (mut motors, line) = on_the_way(500);
    let before = line.shaft(0, |shaft| shaft.position);
    assert!(before > 0.1);
    assert!(motors.halt().unwrap());
    line.wait(Duration::from_secs(2));
    assert_eq!(line.shaft(0, |shaft| shaft.position), before);
    assert!(matches!(motors.read(&[0]).unwrap()[0], Answer::Good(_)));
    motors.send_goals(&[(0, before + 0.03)]).unwrap();
    line.wait(Duration::from_millis(50));
    let speed = line.shaft(0, |shaft| shaft.speed);
    assert!((speed - 0.3).abs() < 0.01, "{speed}");
    line.wait(Duration::from_secs(1));
    assert!((line.shaft(0, |shaft| shaft.position) - before - 0.03).abs() < 0.001);
}

#[test]
fn the_end_of_the_program_cancels_the_jog() {
    // Also one that the controller has not answered yet.
    for wait in [0, 500] {
        let (motors, line) = on_the_way(wait);
        drop(motors);
        let before = line.shaft(0, |shaft| shaft.position);
        line.wait(Duration::from_secs(2));
        assert_eq!(line.shaft(0, |shaft| shaft.position), before);
    }
}

#[test]
fn a_jog_that_starts_after_the_cancel_is_canceled_too() {
    let (mut motors, line) = on_the_way(500);
    motors.halt().unwrap();
    // The answer to a jog that was still in the buffer of the controller.
    motors.waiting = Some(motors.link.now());
    motors.partial = b"ok\r\n".to_vec();
    let before = line.messages();
    motors.read(&[0]).unwrap();
    // The request for a report, and at least one more cancel.
    assert!(line.messages() - before >= 2);
    assert!(!motors.halting);
}
