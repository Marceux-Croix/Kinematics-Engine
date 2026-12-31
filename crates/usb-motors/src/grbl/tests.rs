use super::*;
use crate::doubles::{GrblBoard, SimLink};

fn look(change: impl FnOnce(&mut GrblBoard)) -> (Result<Option<Found>, String>, SimLink) {
    let mut board = GrblBoard::new();
    change(&mut board);
    let line = SimLink::new(board);
    let mut link: Box<dyn Link> = Box::new(line.clone());
    (find(&mut link), line)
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
