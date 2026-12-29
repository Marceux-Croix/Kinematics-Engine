//! Moves the simulated arm through the safety rules.

use control::*;
use device::MotorId;
use mechanism::{Gripper, JointId, Mechanism};
use motion::{ContactChecker, Pace, Surroundings, find_tip};
use nalgebra::{Point3, Vector3};
use safety::{
    Guard, Limits,
    messages::{Mode, Request},
};
use sequence::{Action, Sequence, Stage, Step, fingerprint, plan};
use sim::{ArmDesign, Clock, SimMotorBus, SimWorld, desktop_arm};
use std::time::Duration;

const CYCLE: Duration = Duration::from_millis(20);

struct Bench {
    guard: Guard,
    world: SimWorld,
    model: Mechanism,
    around: Surroundings,
    mover: Mover,
}

impl Bench {
    fn new() -> Self {
        let design = desktop_arm();
        Self::with(design.clone(), design.mechanism)
    }

    fn with(design: ArmDesign, model: Mechanism) -> Self {
        let world = SimWorld::new(design, Clock::manual());
        let bus = SimMotorBus::new(world.clone());
        let mut guard = Guard::new(Box::new(bus), Limits::default()).unwrap();
        guard.obey(Request::AreaIsClear, world.clock().now());
        guard.cycle(world.clock().now());
        Self {
            guard,
            world,
            model,
            around: Surroundings {
                blocks: vec![],
                table: Some(0.0),
            },
            mover: Mover::default(),
        }
    }

    fn joints(&self) -> Vec<f64> {
        let states = self.guard.states();
        let read =
            |motor: &mechanism::MotorAddress| states.iter().find(|s| s.id.0 == motor.0)?.position;
        (0..self.model.joints.len())
            .map(|j| {
                self.model
                    .actuation
                    .joint_position(JointId(j), read)
                    .unwrap()
            })
            .collect()
    }

    fn tip(&self) -> Point3<f64> {
        let tip = find_tip(&self.model).unwrap();
        tip.place(&self.model, &self.world.truth().joints).unwrap()
    }

    fn now(&self) -> Duration {
        self.world.clock().now()
    }

    fn cycle(&mut self) -> Cycle {
        self.world.clock().wait(CYCLE);
        let now = self.now();
        self.guard.obey(Request::Alive, now);
        self.guard.cycle(now);
        assert_eq!(self.guard.mode(), Mode::Ready, "{:?}", self.guard.reason());
        let present = self.joints();
        let checker = ContactChecker::new(&self.model, &self.around, 0.003);
        let scene = Scene {
            model: &self.model,
            checker: &checker,
        };
        let cycle = self.mover.cycle(&scene, &present, now, 0.02);
        for (joint, goal) in cycle.goals.iter().enumerate() {
            let Some(goal) = goal else { continue };
            let asked = self.model.actuation.motor_goal(JointId(joint), *goal);
            let (motor, position) = asked.unwrap();
            let motor = MotorId(motor.0);
            self.guard.obey(Request::Goal { motor, position }, now);
        }
        cycle
    }

    fn drag(&mut self, joint: usize, position: f64) {
        let checker = ContactChecker::new(&self.model, &self.around, 0.003);
        let scene = Scene {
            model: &self.model,
            checker: &checker,
        };
        self.mover.drag(&scene, joint, position);
    }

    fn free(&self) -> f64 {
        let design = &self.world.design().mechanism;
        let checker = ContactChecker::new(design, &self.around, 0.0);
        checker.free_distance(&self.world.truth().joints)
    }

    fn run(&mut self, steps: Vec<Step>) {
        let sequence = Sequence {
            name: "test".into(),
            model: fingerprint(&self.model),
            steps,
        };
        let checker = ContactChecker::new(&self.model, &self.around, 0.003);
        let stage = Stage {
            model: &self.model,
            checker: &checker,
            pace: Pace::default(),
        };
        let present = self.joints();
        let legs = plan(&sequence, &stage, &present).unwrap();
        self.mover.run(legs, Duration::ZERO, &present);
    }

    fn until_done(&mut self) -> usize {
        for cycle in 0..5000 {
            if self.cycle().finished {
                return cycle;
            }
        }
        panic!("the motion never ended");
    }
}

fn pose(positions: &[f64]) -> Step {
    let named = positions.iter().enumerate();
    Step {
        name: "pose".into(),
        action: Action::Pose {
            motors: named.map(|(i, p)| ((i + 1).to_string(), *p)).collect(),
        },
    }
}

#[test]
fn a_dragged_joint_goes_to_its_place() {
    let mut bench = Bench::new();
    bench.drag(0, 1.1);
    bench.drag(3, -0.4);
    for _ in 0..150 {
        bench.cycle();
    }
    let joints = bench.world.truth().joints;
    assert!((joints[0] - 1.1).abs() < 0.01 && (joints[3] + 0.4).abs() < 0.01);
    assert!(bench.mover.is_resting(), "a drag that has arrived is over");
}

#[test]
fn a_drag_into_the_table_stops_before_it() {
    let mut bench = Bench::new();
    bench.drag(1, 1.7);
    let mut blocked = None;
    for _ in 0..300 {
        blocked = blocked.or(bench.cycle().blocked);
        assert!(bench.free() > 0.0, "the arm touched the table");
    }
    assert_eq!(blocked, Some(Blocked::Contact));
    println!("{:.1} mm left", 1000.0 * bench.free());
    // The way back is open.
    bench.drag(1, 0.2);
    for _ in 0..200 {
        assert_eq!(bench.cycle().blocked, None);
    }
    assert!((bench.world.truth().joints[1] - 0.2).abs() < 0.01);
}

/// K4: the joint moves while the control is held and stops when it is released.
#[test]
fn a_joint_moves_while_its_control_is_held() {
    let mut bench = Bench::new();
    for _ in 0..50 {
        let (joints, now) = (bench.joints(), bench.now());
        let jog = Jog::Joint {
            joint: 0,
            speed: 1.0,
        };
        bench.mover.jog(jog, &joints, now);
        bench.cycle();
    }
    let held = bench.world.truth().joints[0];
    assert!(held > 0.25, "moved only {held}");
    bench.mover.end_jog();
    for _ in 0..50 {
        bench.cycle();
    }
    let rest = bench.world.truth().joints[0];
    println!("released at {held:.3}, at rest at {rest:.3}");
    assert!(rest - held < 0.09, "went on after the release");
}

/// The window may crash or lose its connection with the control held.
#[test]
fn silence_ends_a_held_motion() {
    let mut bench = Bench::new();
    let (joints, now) = (bench.joints(), bench.now());
    let jog = Jog::Joint {
        joint: 0,
        speed: -1.0,
    };
    bench.mover.jog(jog, &joints, now);
    for _ in 0..60 {
        bench.cycle();
    }
    assert!(bench.mover.is_resting());
    let rest = bench.world.truth().joints[0];
    for _ in 0..50 {
        bench.cycle();
    }
    assert!((bench.world.truth().joints[0] - rest).abs() < 0.01);
    assert!(rest > -0.2);
}

#[test]
fn the_tip_moves_in_a_straight_line() {
    for direction in [
        [1.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.6, 0.5, -0.6],
    ] {
        let mut bench = Bench::new();
        bench.drag(1, 0.3);
        bench.drag(2, 1.2);
        for _ in 0..150 {
            bench.cycle();
        }
        let start = bench.tip();
        let along = Vector3::from(direction).normalize();
        let mut worst: f64 = 0.0;
        for _ in 0..60 {
            let (joints, now) = (bench.joints(), bench.now());
            bench.mover.jog(Jog::Tip { direction }, &joints, now);
            bench.cycle();
            let moved = bench.tip() - start;
            worst = worst.max((moved - along * moved.dot(&along)).norm());
        }
        let far = (bench.tip() - start).dot(&along);
        println!(
            "{direction:?}: {:.0} mm, off by {:.1} mm",
            1000.0 * far,
            1000.0 * worst
        );
        assert!(far > 0.04 && worst < 0.006);
    }
}

/// Near a stretched pose the tip may stop, but it must not wander off its line.
#[test]
fn the_tip_never_leaves_its_line() {
    for pose in [
        [0.0, 0.0, 0.05],
        [0.4, 0.1, 0.4],
        [0.5, 0.9, 0.0],
        [0.0, -0.3, 0.6],
    ] {
        for direction in [
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.0, 0.0, -1.0],
        ] {
            let mut bench = Bench::new();
            for (joint, position) in pose.into_iter().enumerate() {
                bench.drag(joint, position);
            }
            for _ in 0..120 {
                bench.cycle();
            }
            let start = bench.tip();
            let along = Vector3::from(direction);
            let mut worst: f64 = 0.0;
            for _ in 0..80 {
                let (joints, now) = (bench.joints(), bench.now());
                bench.mover.jog(Jog::Tip { direction }, &joints, now);
                let blocked = bench.cycle().blocked.is_some();
                let moved = bench.tip() - start;
                worst = worst.max((moved - along * moved.dot(&along)).norm());
                if blocked {
                    break;
                }
            }
            println!("{pose:?} {direction:?}: off by {:.1} mm", 1000.0 * worst);
            assert!(worst < 0.012);
        }
    }
}

#[test]
fn a_jog_ends_at_the_end_of_the_range() {
    let mut bench = Bench::new();
    let mut blocked = None;
    for _ in 0..500 {
        let (joints, now) = (bench.joints(), bench.now());
        let jog = Jog::Joint {
            joint: 4,
            speed: 1.0,
        };
        if blocked.is_none() {
            bench.mover.jog(jog, &joints, now);
        }
        blocked = blocked.or(bench.cycle().blocked);
    }
    assert_eq!(blocked, Some(Blocked::EndOfRange));
}

#[test]
fn a_plan_can_pause_and_go_on() {
    let mut bench = Bench::new();
    let goal = [0.8, -0.2, 0.9, 0.3, 0.1, 0.0];
    bench.run(vec![pose(&goal)]);
    for _ in 0..40 {
        bench.cycle();
    }
    assert_eq!(
        bench.mover.progress().map(|p| (p.step, p.paused)),
        Some((0, false))
    );
    bench.mover.pause(true);
    for _ in 0..60 {
        bench.cycle();
    }
    let rest = bench.world.truth().joints;
    for _ in 0..50 {
        assert!(!bench.cycle().finished);
    }
    for (a, b) in rest.iter().zip(bench.world.truth().joints) {
        assert!((a - b).abs() < 2e-3, "it moves while it is paused");
    }
    bench.mover.pause(false);
    bench.until_done();
    let states = bench.guard.states();
    for (state, goal) in states.iter().zip(goal) {
        assert!((state.position.unwrap() - goal).abs() < 0.01);
    }
}

/// The last joint plays the gripper. An object keeps it from closing.
#[test]
fn the_gripper_holds_an_object_and_the_arm_goes_on() {
    let mut design = desktop_arm();
    let mut model = design.mechanism.clone();
    model.gripper = Some(Gripper {
        joint: JointId(5),
        open: 1.0,
        closed: -0.5,
    });
    design.mechanism.joints[5].range.value[0] = -0.1;
    let mut bench = Bench::with(design, model);
    let grip = |open| Step {
        name: "grip".into(),
        action: Action::Gripper { open },
    };
    let away = pose(&[0.8, -0.2, 0.9, 0.3, 0.1]);
    bench.run(vec![grip(true), grip(false), away, grip(true)]);
    let (mut opened, mut held, mut carried) = (false, false, false);
    loop {
        let cycle = bench.cycle();
        let gripper = bench.world.truth().joints[5];
        match bench.mover.progress().map(|progress| progress.step) {
            Some(1) => opened |= gripper > 0.95,
            Some(2) => {
                held |= (gripper + 0.1).abs() < 0.01;
                carried = (gripper + 0.1).abs() < 0.01;
            }
            _ => {}
        }
        if cycle.finished {
            break;
        }
    }
    assert!(opened && held && carried);
    assert!(bench.world.truth().joints[5] > 0.95);
}

#[test]
fn a_tip_step_waits_where_it_arrives_until_it_may_go_on() {
    let mut bench = Bench::new();
    let tip = find_tip(&bench.model).unwrap();
    let mut pose_there = bench.joints();
    pose_there[0] += 0.3;
    let place: [f64; 3] = tip.place(&bench.model, &pose_there).unwrap().coords.into();
    bench.run(vec![
        Step {
            name: "there".into(),
            action: Action::Tip { place },
        },
        Step {
            name: "wait".into(),
            action: Action::Wait { seconds: 0.1 },
        },
    ]);
    let reached = (0..2000).find_map(|_| bench.cycle().reached);
    let reached = reached.expect("the tip arrives");
    assert_eq!(reached[0].place, place);
    for _ in 0..100 {
        let cycle = bench.cycle();
        assert!(!cycle.finished && cycle.reached.is_none());
    }
    assert_eq!(bench.mover.progress().unwrap().step, 0);
    bench.mover.go_on();
    bench.until_done();
}
