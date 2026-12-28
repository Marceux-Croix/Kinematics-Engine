//! Learns simulated arms from pictures alone, and compares with the truth.

use device::{Camera, MotorBus};
use estimator::{Fit, Observations, find_structure, fit, to_mechanism};
use learner::{InformedExplorer, Plan, Tools, watch_arm};
use mechanism::CameraModel;
use motion::find_tip;
use nalgebra::{Point3, Vector3};
use rand::{RngExt, SeedableRng, rngs::StdRng};
use sim::*;
use vision::ClassicTracker;

const SIZE: [u32; 2] = [1280, 720];
/// Usual tracking error in pixels, assumed by the estimator.
const NOISE: f64 = 0.4;

struct Outcome {
    middle: f64,
    known: usize,
    /// Joints that are wrong by more than 5 degrees but reported as certain.
    misled: usize,
    /// Usual error of the predicted tip position, as a share of the arm's reach.
    tip_error: f64,
    /// The largest one, which K1 limits to 2% of reach.
    worst_tip_error: f64,
}

/// The usual and the largest error. Moves the arm to poses that the fit has not seen, and compares where the
/// learned model puts its tip with where that spot on the arm really is.
fn tip_error(
    world: &SimWorld,
    camera: &CameraModel,
    start: &Truth,
    fit: &Fit,
    seen: &Observations,
) -> [f64; 2] {
    let design = &world.design().mechanism;
    let names: Vec<_> = design.actuators.iter().map(|a| a.address.clone()).collect();
    let learned = to_mechanism(fit, seen, &names);
    let Some(tip) = find_tip(&learned) else {
        return [f64::INFINITY; 2];
    };
    // One known length gives the size: the distance from the lens to joint 2.
    let eye = camera.pose.value.translation.vector;
    let frame = start.link_poses[2];
    let axis = frame * design.joints[1].axis.value;
    let true_distance = (frame.translation.vector - eye).cross(&axis).norm();
    let screw = fit.screws[1];
    let learned_distance = screw.through.coords.cross(&screw.direction).norm();
    let size = true_distance / learned_distance;
    let to_world = |point: Point3<f64>| -> Point3<f64> {
        let in_camera = learned.cameras[0].pose.value.inverse() * point;
        camera.pose.value * Point3::from(in_camera.coords * size)
    };

    let joints = learned.joints.len();
    let spot = start.link_poses[joints].inverse()
        * to_world(tip.place(&learned, &vec![0.0; joints]).unwrap());
    let reach: f64 = design.links[1..].iter().map(|link| link.shape[0].1.z).sum();
    let mut rng = StdRng::seed_from_u64(99);
    let mut errors: Vec<f64> = (0..20)
        .map(|_| {
            let moves: Vec<f64> = (0..joints).map(|_| rng.random_range(-0.45..0.45)).collect();
            let ratio = |joint: usize| design.actuation.terms[joint].ratio;
            let truth: Vec<f64> = (0..joints)
                .map(|j| start.joints[j] + ratio(j) * moves[j])
                .collect();
            let real = mechanism::link_poses(design, &truth).unwrap()[joints] * spot;
            let predicted = to_world(tip.place(&learned, &moves).unwrap());
            (predicted - real).norm() / reach
        })
        .collect();
    errors.sort_by(f64::total_cmp);
    println!(
        "  worst tip error {:.2}% of reach",
        100.0 * errors[errors.len() - 1]
    );
    [errors[errors.len() / 2], errors[errors.len() - 1]]
}

fn learn(design: ArmDesign, cameras: usize, poor: Option<u64>) -> Outcome {
    learn_with(design, cameras, poor, &Plan::default())
}

/// The true pose at the start, with the play in the gears taken up as the
/// learning routine does it. The arm goes back to its first goals.
fn truth_from_below(world: &SimWorld, margin: f64) -> Truth {
    let mut bus = SimMotorBus::new(world.clone());
    let motors = bus.scan().unwrap();
    let start: Vec<f64> = motors
        .iter()
        .map(|m| bus.read(&m.id).unwrap().position.unwrap())
        .collect();
    for offset in [-margin, 0.0] {
        for (motor, position) in motors.iter().zip(&start) {
            bus.set_goal(&motor.id, position + offset).unwrap();
        }
        for _ in 0..100 {
            world.clock().wait(std::time::Duration::from_millis(20));
            world.truth();
        }
    }
    world.truth()
}

fn learn_with(design: ArmDesign, cameras: usize, poor: Option<u64>, plan: &Plan) -> Outcome {
    let world = SimWorld::new(design, Clock::manual());
    let target = Point3::new(0.0, 0.0, 0.24);
    let eyes = [
        Point3::new(0.62, -0.42, 0.45),
        Point3::new(-0.20, -0.75, 0.38),
    ];
    let models: Vec<CameraModel> = eyes[..cameras]
        .iter()
        .map(|eye| webcam("test", *eye, target, 58.0, SIZE))
        .collect();
    let mut cameras: Vec<Box<dyn Camera>> = vec![];
    for (index, model) in models.iter().enumerate() {
        let camera = SimCamera::new(world.clone(), model.clone(), SIZE);
        cameras.push(Box::new(match poor {
            Some(seed) => camera.with_faults(WebcamFaults::poor(seed + index as u64)),
            None => camera,
        }));
    }
    let clock = world.clock().clone();
    let start = truth_from_below(&world, plan.take_up);
    let mut explorer = InformedExplorer::new(NOISE, 1);
    // For surveys: how many poses are random before the informed ones begin, and how
    // many there are in all.
    if let Ok(most) = std::env::var("MOST") {
        explorer.most = most.parse().unwrap();
    }
    if let Ok(first) = std::env::var("FIRST") {
        explorer.first = first.parse().unwrap();
    }
    let tools = Tools {
        bus: &mut SimMotorBus::new(world.clone()),
        cameras: &mut cameras,
        wait: &mut |time| clock.wait(time),
        tracker: &|| Box::<ClassicTracker>::default(),
        explorer: &mut explorer,
        progress: &mut |_| {},
    };
    let seen = watch_arm(tools, plan).unwrap().seen;
    println!(
        "{} poses, gains {:.3?}, errors {:.5?}",
        seen.motors.len(),
        explorer.gains,
        explorer.errors
    );
    println!("{} points", seen.tracks.len());
    if let Ok(file) = std::env::var("KEEP") {
        std::fs::write(file, serde_json::to_string(&seen).unwrap()).unwrap();
    }
    let mut outcome = Outcome {
        middle: f64::INFINITY,
        known: 0,
        misled: 0,
        tip_error: f64::INFINITY,
        worst_tip_error: f64::INFINITY,
    };
    let fit = match fit(&seen, &find_structure(&seen, NOISE), NOISE) {
        Ok(fit) => fit,
        Err(error) => {
            println!("  no answer: {error}");
            return outcome;
        }
    };
    let mechanism = &world.design().mechanism;
    let to_camera = models[0].pose.value.inverse();
    let mut errors: Vec<f64> = vec![];
    for (motor, joint) in mechanism.joints.iter().enumerate() {
        let sign = mechanism.actuation.terms[motor].ratio.signum();
        let truth: Vector3<f64> =
            to_camera * (start.link_poses[motor + 1] * (joint.axis.value * sign));
        let error = truth.angle(&fit.screws[motor].direction).to_degrees();
        let known = fit.doubt(motor).is_none();
        let parent = fit.structure.parent[motor];
        let apart = fit.disagreement[motor].to_degrees();
        println!(
            "  joint {}: known {known}, {error:.2} deg, parts {apart:.2} deg apart, parent {parent:?}",
            motor + 1
        );
        if known {
            errors.push(error);
        }
    }
    let focal = fit.lenses[0].focal / models[0].lens.value.focal;
    let on_arm = fit.structure.link_of_track.iter().flatten().count();
    let kept = fit.points.iter().flatten().count();
    println!(
        "  {kept} of {on_arm} points kept, ratios {:.3?}",
        fit.ratios
    );
    println!("  focal x{focal:.3}, {:.2} px", fit.pixel_error);
    [outcome.tip_error, outcome.worst_tip_error] =
        tip_error(&world, &models[0], &start, &fit, &seen);
    println!("  tip error {:.2}% of reach", 100.0 * outcome.tip_error);
    errors.sort_by(f64::total_cmp);
    outcome.known = errors.len();
    outcome.misled = errors.iter().filter(|error| **error > 5.0).count();
    if !errors.is_empty() {
        let half = errors.len() / 2;
        outcome.middle = (errors[half] + errors[(errors.len() - 1) / 2]) / 2.0;
    }
    outcome
}

fn arm_with(surface: Surface) -> ArmDesign {
    ArmDesign {
        surface,
        ..desktop_arm()
    }
}

#[test]
fn learns_from_clean_pictures() {
    let outcome = learn(desktop_arm(), 1, None);
    assert!(outcome.middle < 1.5 && outcome.known == 6);
    assert!(outcome.tip_error < 0.05);
}

#[test]
fn learns_from_a_poor_webcam() {
    let outcome = learn(desktop_arm(), 1, Some(1));
    // L4, L5 and K1, with the webcam of C2.
    assert!(outcome.middle < 0.5 && outcome.known >= 5);
    assert!(outcome.tip_error < 0.02 && outcome.worst_tip_error < 0.02);
}

#[test]
fn learns_from_two_poor_webcams() {
    let outcome = learn(desktop_arm(), 2, Some(1));
    assert!(outcome.middle < 1.5 && outcome.known >= 5);
    assert!(outcome.tip_error < 0.05);
}

#[test]
fn learns_a_stickered_arm_from_a_poor_webcam() {
    let outcome = learn(arm_with(Surface::Stickered), 1, Some(1));
    assert!(outcome.middle < 1.5 && outcome.known >= 5);
    assert!(outcome.tip_error < 0.05);
}

/// A bare arm may be too hard, but the program must not claim a wrong answer.
#[test]
fn a_bare_arm_gives_no_false_certainty() {
    let outcome = learn(arm_with(Surface::Bare), 1, Some(1));
    let Outcome { known, middle, .. } = outcome;
    println!("{known} of 6 joints known, middle {middle:.2} deg");
    assert_eq!(outcome.misled, 0);
}

/// Gears with 1.7 degrees of play. The test shows that arriving from one side is
/// what makes them harmless.
#[test]
fn loose_gears_do_no_harm() {
    let loose = || ArmDesign {
        slack: 0.03,
        ..desktop_arm()
    };
    let outcome = learn(loose(), 1, None);
    assert!(outcome.middle < 0.5 && outcome.known >= 5);
    assert!(outcome.tip_error < 0.02);
}

#[test]
#[ignore = "shows what happens without the precaution"]
fn loose_gears_without_the_precaution() {
    let loose = ArmDesign {
        slack: 0.03,
        ..desktop_arm()
    };
    let plan = Plan {
        take_up: 0.0,
        ..Plan::default()
    };
    learn_with(loose, 1, None, &plan);
}

/// One poor webcam out of many, chosen with the variable `SEED`. `BARE` takes away
/// the marks on the arm.
#[test]
#[ignore = "for surveys: run it with several seeds"]
fn one_poor_webcam() {
    let seed = std::env::var("SEED").map_or(1, |seed| seed.parse().unwrap());
    let surface = match std::env::var("BARE") {
        Ok(_) => Surface::Bare,
        Err(_) => desktop_arm().surface,
    };
    let outcome = learn(arm_with(surface), 1, Some(seed));
    println!(
        "seed {seed}: {} known, axes {:.2} deg, tip {:.2}%, worst {:.2}%",
        outcome.known,
        outcome.middle,
        100.0 * outcome.tip_error,
        100.0 * outcome.worst_tip_error
    );
    assert_eq!(outcome.misled, 0);
}

/// Random arms that nobody looked at while the program was written.
#[test]
#[ignore = "takes several minutes"]
fn survey_of_random_arms_from_a_poor_webcam() {
    let mut middles = vec![];
    let (mut known, mut misled) = (0, 0);
    for seed in 200..206 {
        println!("arm {seed}");
        let outcome = learn(random_arm(seed, 5), 1, Some(seed));
        middles.push(outcome.middle);
        known += outcome.known;
        misled += outcome.misled;
    }
    println!("{known} of 30 joints known, {misled} wrong but certain, middles {middles:.2?}");
    assert_eq!(misled, 0);
}
