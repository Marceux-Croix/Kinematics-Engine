//! Finds the ends of travel of simulated arms, through the safety rules.

use device::{DeviceError, MotorBus, MotorId, MotorInfo, MotorState};
use learner::{End, ProbePlan, Prober};
use motion::{ContactChecker, Surroundings};
use safety::{
    Guard, Limits,
    messages::{Mode, Request},
};
use sim::*;
use std::{cell::RefCell, rc::Rc, time::Duration};

/// The safety rules in the same process, on simulated time.
#[derive(Clone)]
struct Guarded {
    guard: Rc<RefCell<Guard>>,
    world: SimWorld,
}

// The test uses one thread only.
unsafe impl Send for Guarded {}

impl Guarded {
    fn ask(&self, request: Request) -> Result<(), DeviceError> {
        let mut guard = self.guard.borrow_mut();
        guard.obey(request, self.world.clock().now());
        let reason = guard.reason().unwrap_or_default().to_string();
        assert_eq!(guard.mode(), Mode::Ready, "{reason}");
        Ok(())
    }

    fn wait(&self, time: Duration) {
        for _ in 0..time.as_millis().div_ceil(20) {
            self.world.clock().wait(Duration::from_millis(20));
            let now = self.world.clock().now();
            let mut guard = self.guard.borrow_mut();
            guard.obey(Request::Alive, now);
            guard.cycle(now);
        }
    }
}

impl MotorBus for Guarded {
    fn scan(&mut self) -> Result<Vec<MotorInfo>, DeviceError> {
        Ok(self.guard.borrow().motors())
    }
    fn read(&mut self, id: &MotorId) -> Result<MotorState, DeviceError> {
        let states = self.guard.borrow().states();
        let state = states.into_iter().find(|state| state.id == *id);
        state.ok_or_else(|| DeviceError::UnknownMotor(id.0.clone()))
    }
    fn set_goal(&mut self, id: &MotorId, position: f64) -> Result<(), DeviceError> {
        let motor = id.clone();
        self.ask(Request::Goal { motor, position })
    }
    fn set_caps(&mut self, id: &MotorId, speed: f64, torque: f64) -> Result<(), DeviceError> {
        let motor = id.clone();
        self.ask(Request::Caps {
            motor,
            speed,
            torque,
        })
    }
    fn set_torque(&mut self, _: &MotorId, _: bool) -> Result<(), DeviceError> {
        Ok(())
    }
}

/// Ends as joint positions, low before high, with whether each one was proven.
fn probe(design: ArmDesign, table: Option<f64>) -> Vec<[(f64, bool); 2]> {
    probe_with(design, table, ProbePlan::default())
}

fn probe_with(design: ArmDesign, table: Option<f64>, plan: ProbePlan) -> Vec<[(f64, bool); 2]> {
    let world = SimWorld::new(design, Clock::manual());
    let bus = SimMotorBus::new(world.clone());
    let guard = Guard::new(Box::new(bus), Limits::default()).unwrap();
    let mut bus = Guarded {
        guard: Rc::new(RefCell::new(guard)),
        world: world.clone(),
    };
    bus.ask(Request::AreaIsClear).unwrap();
    bus.wait(Duration::from_millis(20));
    let motors = bus.scan().unwrap();
    let start: Vec<f64> = motors
        .iter()
        .map(|motor| bus.read(&motor.id).unwrap().position.unwrap())
        .collect();
    let visited: Vec<[f64; 2]> = start.iter().map(|at| [at - 0.45, at + 0.45]).collect();

    let arm = &world.design().mechanism;
    let to_joints = |motors: &[f64]| -> Vec<f64> {
        let terms = arm.actuation.terms.iter().zip(motors);
        terms
            .map(|(term, motor)| term.ratio * motor + arm.actuation.joint_offsets[&term.joint])
            .collect()
    };
    let around = Surroundings {
        blocks: vec![],
        table,
    };
    let checker = ContactChecker::new(arm, &around, 0.003);
    let is_free = |motors: &[f64]| checker.is_free(&to_joints(motors));
    let waiting = bus.clone();
    let mut moving = bus.clone();
    let ends = Prober {
        bus: &mut moving,
        wait: &mut |time| waiting.wait(time),
        is_free: &is_free,
        plan,
    }
    .probe_all(&motors, &start, &visited)
    .unwrap();
    assert_eq!(bus.guard.borrow().mode(), Mode::Ready);

    let joint = |index: usize, end: End| {
        let term = &arm.actuation.terms[index];
        let place = term.ratio * end.position() + arm.actuation.joint_offsets[&term.joint];
        (place, matches!(end, End::Found(_)))
    };
    let ends = ends.iter().enumerate().map(|(index, pair)| {
        let mut pair = pair.map(|end| joint(index, end));
        pair.sort_by(|a, b| a.0.total_cmp(&b.0));
        pair
    });
    ends.collect()
}

#[test]
fn proven_ends_are_within_three_degrees_and_never_past_the_stop() {
    let design = desktop_arm();
    // Without a word about the table, the arm finds out by touching it.
    for around in [Some(0.0), None] {
        check_ends(design.clone(), around);
    }
}

fn check_ends(design: ArmDesign, table: Option<f64>) {
    let truth: Vec<[f64; 2]> = design
        .mechanism
        .joints
        .iter()
        .map(|j| j.range.value)
        .collect();
    let ends = probe(design, table);
    let mut proven = 0;
    for (index, (found, truth)) in ends.iter().zip(&truth).enumerate() {
        println!("joint {}: found {found:.3?}, true {truth:.3?}", index + 1);
        for side in 0..2 {
            let (place, sure) = found[side];
            assert!(place > truth[0] && place < truth[1], "past the stop");
            // A place where the table holds the arm must not count as proven.
            if sure {
                proven += 1;
                assert!((place - truth[side]).abs() < 3.0_f64.to_radians());
            }
        }
    }
    assert!(proven >= 8, "only {proven} of 12 ends are proven");
}

/// Joint 2 sticks at 0.9 when little torque is left over from holding the arm up.
#[test]
fn a_sticky_spot_is_not_taken_for_the_end() {
    let sticky = |torque| ArmDesign {
        sticky: Some((1, 0.9, torque)),
        // The table would hold the arm before the end that this test is about.
        table: None,
        ..desktop_arm()
    };
    for torque in [0.10, 0.20, 0.25, 0.30] {
        let [_, (place, sure)] = probe(sticky(torque), None)[1];
        println!("sticks below {torque}: end at {place:.3}, proven {sure}");
        assert!(sure && place > 1.6, "a sticky spot was reported as the end");
    }
    // Without the firmer push the same spot does fool the search, which shows
    // that the joint really sticks there.
    let gentle = ProbePlan {
        firm_torque: 0.35,
        ..ProbePlan::default()
    };
    let [_, (place, _)] = probe_with(sticky(0.25), None, gentle)[1];
    assert!(place < 0.9, "the joint never stuck, so nothing was tested");
}
