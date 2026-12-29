//! Motion of machines with closed loops and with several tips.

use control::*;
use device::{MotorBus, MotorId};
use mechanism::{Mechanism, solve_passive};
use motion::{ContactChecker, Pace, Surroundings, find_tips};
use sequence::{Action, Sequence, Stage, Step, TipTarget, fingerprint, from_json, plan, to_json};
use sim::{ArmDesign, Clock, Coupling, SimMotorBus, SimWorld, design_by_name};
use std::time::Duration;

const CYCLE: Duration = Duration::from_millis(20);

/// Joint positions of a simulated machine as a program finds them: the driven ones
/// from the motors, the passive ones solved.
fn joints(model: &Mechanism, bus: &mut SimMotorBus) -> Vec<f64> {
    let motors = bus.scan().unwrap();
    let read: Vec<(String, f64)> = motors
        .iter()
        .map(|motor| {
            let position = bus.read(&motor.id).unwrap().position.unwrap();
            (motor.id.0.clone(), position)
        })
        .collect();
    let all = (0..model.joints.len()).map(|joint| {
        let position = model
            .actuation
            .joint_position(mechanism::JointId(joint), |motor| {
                Some(read.iter().find(|(id, _)| *id == motor.0)?.1)
            });
        position.unwrap_or(0.0)
    });
    solve_passive(model, &all.collect::<Vec<_>>())
}

/// Plans the steps and lets the mover run them on the simulated machine.
fn run(design: ArmDesign, steps: Vec<Step>) -> (Vec<f64>, Vec<f64>) {
    let model = design.mechanism.clone();
    let world = SimWorld::new(design, Clock::manual());
    let mut bus = SimMotorBus::new(world.clone());
    let around = Surroundings::default();
    let checker = ContactChecker::new(&model, &around, 0.001);
    let stage = Stage {
        model: &model,
        checker: &checker,
        pace: Pace::default(),
    };
    let scene = Scene {
        model: &model,
        checker: &checker,
    };
    let start = joints(&model, &mut bus);
    let sequence = Sequence {
        name: "test".into(),
        model: fingerprint(&model),
        steps,
    };
    assert_eq!(from_json(&to_json(&sequence).unwrap()).unwrap(), sequence);
    let legs = plan(&sequence, &stage, &start).unwrap();
    let mut mover = Mover::default();
    mover.run(legs, Duration::ZERO, &start);
    for _ in 0..5000 {
        world.clock().wait(CYCLE);
        let present = joints(&model, &mut bus);
        let cycle = mover.cycle(&scene, &present, world.clock().now(), 0.02);
        for (joint, goal) in cycle.goals.iter().enumerate() {
            let joint = mechanism::JointId(joint);
            let asked = goal.and_then(|goal| model.actuation.motor_goal(joint, goal));
            if let Some((motor, position)) = asked {
                bus.set_goal(&MotorId(motor.0), position).unwrap();
            }
        }
        // The caller would look at the tips here.
        if cycle.reached.is_some() {
            mover.go_on();
        }
        if cycle.finished {
            for _ in 0..50 {
                world.clock().wait(CYCLE);
                world.truth();
            }
            return (joints(&model, &mut bus), world.truth().joints);
        }
    }
    panic!("the motion never ended");
}

fn step(action: Action) -> Step {
    Step {
        name: "step".into(),
        action,
    }
}

#[test]
fn a_closed_loop_runs_a_planned_pose_to_its_end() {
    let design = design_by_name("fourbar:1").unwrap();
    let Coupling::Linked(linkage) = design.coupling.clone() else {
        panic!("a four-bar is linked");
    };
    let motors = [("1".to_string(), 1.2)].into();
    let (found, truth) = run(design, vec![step(Action::Pose { motors })]);
    for ((found, truth), wanted) in found.iter().zip(&truth).zip(linkage.joints(&[1.2])) {
        assert!((found - wanted).abs() < 0.02, "{found} is not {wanted}");
        assert!((found - truth).abs() < 1e-6, "{found} is not {truth}");
    }
}

#[test]
fn a_step_moves_several_tips_at_once() {
    let design = design_by_name("leap").unwrap();
    let model = design.mechanism.clone();
    let tips = find_tips(&model);
    let mut pose = design.start.clone();
    for joint in [0, 2, 4, 6] {
        pose[joint] += 0.4;
    }
    let targets: Vec<TipTarget> = [0, 1]
        .map(|tip| TipTarget {
            tip,
            // Six places, which a file holds exactly.
            place: tips[tip]
                .place(&model, &pose)
                .unwrap()
                .coords
                .map(|v| (v * 1e6).round() / 1e6)
                .into(),
        })
        .into();
    let (found, _) = run(
        design,
        vec![step(Action::Tips {
            targets: targets.clone(),
        })],
    );
    for target in targets {
        let place = tips[target.tip].place(&model, &found).unwrap();
        let off = (place.coords - nalgebra::Vector3::from(target.place)).norm();
        assert!(off < 0.002, "tip {} is {off} away", target.tip);
    }
}

#[test]
fn a_file_from_before_stays_readable() {
    let old = r#"{"version":1,"sequence":{"name":"a","model":"m","steps":[
        {"name":"there","do":"tip","place":[1.0,2.0,3.0]}]}}"#;
    let read = from_json(old).unwrap();
    assert_eq!(
        read.steps[0].action,
        Action::Tip {
            place: [1.0, 2.0, 3.0]
        }
    );
}
