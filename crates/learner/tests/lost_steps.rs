//! Motors that count their steps lose some while the machine learns. The answer must be right or
//! unknown, and it must agree with the counts that the motors have at the end.

#[allow(dead_code)]
mod common;
#[path = "common/exact_eyes.rs"]
mod exact_eyes;

use common::{axis_errors, is_known, truth_from_below};
use device::{Camera, DeviceError, MotorBus, MotorId, MotorInfo, MotorState};
use estimator::{find_structure, fit};
use exact_eyes::{ExactTracker, NumberCamera, Silent, wait};
use learner::{InformedExplorer, LearnError, Plan, Tools, watch_arm};
use mechanism::CameraModel;
use nalgebra::Point3;
use sim::*;
use std::sync::Arc;
use vision::ClassicTracker;

const NOISE: f64 = 0.4;
/// A known joint is wrong when its axis is off by more degrees than this.
const WRONG_AXIS: f64 = 5.0;
/// It is also wrong when it stands more degrees than this from where the count says.
const WRONG_PLACE: f64 = 2.0;

/// Steppers that say that they measure, which shows what happens without the check.
struct Claims(SteppingBus, bool);

impl MotorBus for Claims {
    fn scan(&mut self) -> Result<Vec<MotorInfo>, DeviceError> {
        let mut motors = self.0.scan()?;
        motors.iter_mut().for_each(|m| m.counts_position = self.1);
        Ok(motors)
    }
    fn read(&mut self, id: &MotorId) -> Result<MotorState, DeviceError> {
        self.0.read(id)
    }
    fn set_goal(&mut self, id: &MotorId, position: f64) -> Result<(), DeviceError> {
        self.0.set_goal(id, position)
    }
    fn set_caps(&mut self, id: &MotorId, speed: f64, torque: f64) -> Result<(), DeviceError> {
        self.0.set_caps(id, speed, torque)
    }
    fn set_torque(&mut self, id: &MotorId, on: bool) -> Result<(), DeviceError> {
        self.0.set_torque(id, on)
    }
}

/// How many joints of one run are right, unknown and wrong.
#[derive(Debug, Default, PartialEq)]
struct Tally {
    right: usize,
    unknown: usize,
    wrong: usize,
    error: Option<LearnError>,
    /// How often each motor was found away from its count.
    slips: Vec<usize>,
    /// Whether the run left what a later check of the start position needs.
    has_start_look: bool,
}

/// What the program sees.
#[derive(Clone, Copy, Debug, PartialEq)]
enum View {
    /// Points with a random error, and no picture.
    Exact,
    /// Drawn pictures of a poor webcam.
    Drawn,
}

/// Lets a machine with steppers learn itself, with or without the check of the counts.
fn learn(
    design: ArmDesign,
    cameras: usize,
    stepping: Stepping,
    is_checked: bool,
    view: View,
) -> Tally {
    let joints = design.mechanism.joints.len();
    let world = SimWorld::new(design.clone(), Clock::manual());
    let target = Point3::new(0.0, 0.0, 0.24);
    let eyes = [
        Point3::new(0.62, -0.42, 0.45),
        Point3::new(-0.2, -0.75, 0.38),
    ];
    let models: Vec<CameraModel> = eyes[..cameras]
        .iter()
        .map(|eye| webcam("test", *eye, target, 58.0, [1280, 720]))
        .collect();
    let mut cameras: Vec<Box<dyn Camera>> = (0..cameras)
        .map(|number| {
            let (world, model) = (world.clone(), models[number].clone());
            match view {
                View::Exact => Box::new(NumberCamera {
                    world,
                    number: number as u8,
                }) as Box<dyn Camera>,
                View::Drawn => {
                    let faults = WebcamFaults::poor(number as u64);
                    Box::new(SimCamera::new(world, model, [1280, 720]).with_faults(faults))
                }
            }
        })
        .collect();
    let plan = Plan::default();
    let start = truth_from_below(&world, plan.take_up);
    let mut bus = Claims(SteppingBus::new(world.clone(), stepping), is_checked);
    let design = Arc::new(design);
    let mut own = InformedExplorer::new(NOISE, 1);
    let mut silent = Silent(InformedExplorer::new(NOISE, 1));
    let tools = Tools {
        bus: &mut bus,
        cameras: &mut cameras,
        wait: &mut |time| wait(&world, time),
        tracker: &|| match view {
            View::Exact => Box::new(ExactTracker::new(&design, &models, NOISE, 1)),
            View::Drawn => Box::<ClassicTracker>::default(),
        },
        explorer: match view {
            View::Exact => &mut silent,
            View::Drawn => &mut own,
        },
        progress: &mut |_| {},
        draft: &mut |_| {},
        rest: &mut |_| {},
    };
    let mut tally = Tally::default();
    let watched = match watch_arm(tools, &plan) {
        Ok(watched) => watched,
        Err(error) => {
            tally.unknown = joints;
            tally.error = Some(error);
            return tally;
        }
    };
    let seen = watched.seen;
    tally.slips = watched.counted.slips;
    tally.has_start_look = watched.start_look.is_some();
    if let Some(start) = watched.start_look.filter(|_| view == View::Drawn) {
        // The machine stands at the start position after a run.
        let mut look = || -> Vec<Option<vision::Gray>> {
            let cameras = cameras.iter_mut();
            let frames = cameras.map(|c| (0..4).map(|_| c.capture().unwrap()).collect::<Vec<_>>());
            frames.map(|own| Some(vision::average(&own))).collect()
        };
        println!("  at the start: {:?}", start.judge(&look()));
        let motor = bus.scan().unwrap()[1].id.clone();
        let at = bus.read(&motor).unwrap().position.unwrap();
        bus.set_goal(&motor, at + 0.126).unwrap();
        for _ in 0..200 {
            wait(&world, std::time::Duration::from_millis(20));
            bus.read(&motor).unwrap();
        }
        println!("  7 degrees away: {:?}", start.judge(&look()));
        bus.set_goal(&motor, at).unwrap();
        for _ in 0..200 {
            wait(&world, std::time::Duration::from_millis(20));
            bus.read(&motor).unwrap();
        }
    }
    let Ok(fit) = fit(&seen, &find_structure(&seen, NOISE), NOISE) else {
        tally.unknown = joints;
        return tally;
    };
    // The model puts the reference pose at the counts of the first look.
    let now = world.truth();
    let motors = bus.scan().unwrap();
    let axes = axis_errors(&world, &models, &start, &fit, &seen);
    for (motor, axis) in axes.into_iter().enumerate() {
        let count = bus.read(&motors[motor].id).unwrap().position.unwrap();
        let ratio = design.mechanism.actuation.terms[motor].ratio;
        let told = (count - seen.motors[0][motor]) * ratio;
        let place = (told - (now.joints[motor] - start.joints[motor])).to_degrees();
        let is_known =
            is_known(&fit, motor) && !watched.counted.unsure.get(motor).copied().unwrap_or(false);
        println!("  motor {motor}: known {is_known}, axis {axis:.2}, place {place:.2} degrees off");
        match (is_known, axis > WRONG_AXIS || place.abs() > WRONG_PLACE) {
            (false, _) => tally.unknown += 1,
            (true, false) => tally.right += 1,
            (true, true) => tally.wrong += 1,
        }
    }
    tally
}

fn slips(gear: f64, slips: &[(usize, usize, i32)]) -> Stepping {
    let slip = |&(motor, goal, cycles)| Slip {
        motor,
        goal,
        cycles,
    };
    Stepping {
        slips: slips.iter().map(slip).collect(),
        ..Stepping::geared(gear)
    }
}

/// The machine with something in the way: the joint of this motor stops so far (radians) above
/// its start.
fn blocked(mut design: ArmDesign, joint: usize, after: f64) -> ArmDesign {
    let end = design.start[joint] + after;
    design.mechanism.joints[joint].range.value[1] = end;
    design
}

#[test]
fn a_machine_that_loses_steps_is_learned_rightly() {
    let slips = slips(1.0, &[(0, 60, 1), (2, 130, -2), (3, 200, 1)]);
    let design = design_by_name("desktop").unwrap();
    let tally = learn(design, 1, slips, true, View::Exact);
    assert_eq!((tally.wrong, tally.error), (0, None));
    assert!(tally.right >= 4, "{} right", tally.right);
    assert!(tally.slips.iter().sum::<usize>() >= 3, "{:?}", tally.slips);
    assert!(tally.has_start_look);
}

/// The motor pushes against the thing at the first moves, and stays clear of it afterward.
#[test]
fn a_machine_with_something_in_the_way_is_learned_rightly() {
    let design = blocked(design_by_name("random:3:5").unwrap(), 2, 0.2);
    let tally = learn(design, 2, Stepping::geared(1.0), true, View::Exact);
    assert_eq!((tally.wrong, tally.error), (0, None));
    assert!(tally.right >= 4, "{} right", tally.right);
    assert!(
        tally.slips[2] >= 2 && tally.slips[2] < 6,
        "{:?}",
        tally.slips
    );
}

/// This is why the check is there. It must stay off for motors that measure.
#[test]
fn motors_that_say_that_they_measure_are_not_checked() {
    let slips = slips(1.0, &[(0, 60, 1), (2, 130, -2), (3, 200, 1)]);
    let design = design_by_name("desktop").unwrap();
    let tally = learn(design, 1, slips, false, View::Exact);
    assert!(tally.wrong > 0 && tally.slips.is_empty(), "{tally:?}");
    assert!(!tally.has_start_look);
}

/// Prints the table of the report. Each run without the check comes beside the same run with it.
/// `RUN` names some of the runs, and `DRAWN` makes pictures in place of exact points.
#[test]
#[ignore = "a survey of many runs"]
fn survey() {
    let machine = |name: &str| design_by_name(name).unwrap();
    let weak = Stepping {
        strongest: Some(0.15),
        ..Stepping::geared(1.0)
    };
    let three = [(0, 60, 1), (2, 130, -2), (3, 200, 1)];
    let runs = [
        ("desktop", machine("desktop"), 1, slips(1.0, &[])),
        ("desktop", machine("desktop"), 1, slips(1.0, &[(1, 90, 1)])),
        ("desktop", machine("desktop"), 1, slips(5.0, &[(1, 90, 1)])),
        ("desktop", machine("desktop"), 1, slips(1.0, &[(1, 90, 5)])),
        ("desktop", machine("desktop"), 1, slips(1.0, &three)),
        ("desktop", machine("desktop"), 2, slips(1.0, &[])),
        ("desktop", machine("desktop"), 2, slips(1.0, &[(1, 90, 1)])),
        ("desktop", machine("desktop"), 2, slips(5.0, &three)),
        ("random", machine("random:3:5"), 1, slips(1.0, &[])),
        (
            "random",
            machine("random:3:5"),
            1,
            slips(1.0, &[(2, 100, 1)]),
        ),
        (
            "random",
            machine("random:3:5"),
            2,
            slips(5.0, &[(2, 100, 1)]),
        ),
        (
            "random",
            machine("random:3:5"),
            2,
            slips(1.0, &[(1, 20, 1), (2, 130, 3), (4, 230, -1)]),
        ),
        (
            "random, last",
            machine("random:3:5"),
            1,
            slips(1.0, &[(4, 140, 2)]),
        ),
        (
            "desktop, blocked",
            blocked(machine("desktop"), 1, 0.3),
            1,
            Stepping::geared(1.0),
        ),
        (
            "random, blocked",
            blocked(machine("random:3:5"), 2, 0.2),
            2,
            Stepping::geared(1.0),
        ),
        ("desktop, weak", machine("desktop"), 1, weak),
    ];
    let wanted = std::env::var("RUN").ok();
    let view = match std::env::var("DRAWN") {
        Ok(_) => View::Drawn,
        Err(_) => View::Exact,
    };
    for (index, (name, design, cameras, stepping)) in runs.into_iter().enumerate() {
        let is_wanted = |list: &String| list.split(',').any(|run| run == index.to_string());
        if !wanted.as_ref().is_none_or(is_wanted) {
            continue;
        }
        for is_checked in [false, true] {
            let begun = std::time::Instant::now();
            let tally = learn(design.clone(), cameras, stepping.clone(), is_checked, view);
            println!(
                "ROW {index} | {name} | webcams {cameras} | cycle {:.1} | {:?} | checked {is_checked} | {} | {} | {} | {:?} | {:?} | {} s",
                stepping.cycle.to_degrees(),
                stepping
                    .slips
                    .iter()
                    .map(|s| (s.motor, s.goal, s.cycles))
                    .collect::<Vec<_>>(),
                tally.right,
                tally.unknown,
                tally.wrong,
                tally.slips,
                tally.error,
                begun.elapsed().as_secs()
            );
        }
    }
}
