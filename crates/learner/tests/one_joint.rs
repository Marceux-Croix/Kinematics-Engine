//! Looks again at one joint that a short first run left uncertain.

#[allow(dead_code)]
mod common;

use common::{axis_errors, is_known, truth_from_below};
use device::{Camera, MotorBus, MotorId};
use estimator::{Observations, Track, find_structure, fit};
use learner::*;
use mechanism::CameraModel;
use nalgebra::{Isometry3, Point3, Vector3};
use sim::*;
use vision::ClassicTracker;

const SIZE: [u32; 2] = [960, 540];
const NOISE: f64 = 0.4;

/// The simulated arm with one poor webcam.
struct Scene {
    world: SimWorld,
    model: CameraModel,
    cameras: Vec<Box<dyn Camera>>,
    bump: Bump,
    /// The true pose at the start.
    start: Truth,
}

/// For each motor, the error of its axis in degrees and whether its joint is known.
type Judgment = Vec<(f64, bool)>;

/// Asks for the usual poses, but never for wider turns.
struct NoWiderTurns(InformedExplorer);

impl Explorer for NoWiderTurns {
    fn next(&mut self, seen: &Observations, reach: f64) -> Option<Vec<f64>> {
        self.0.next(seen, reach)
    }

    fn farther(&mut self, _seen: &Observations, _widest: f64) -> Option<Vec<f64>> {
        None
    }
}

impl Scene {
    fn new(design: ArmDesign) -> Self {
        let world = SimWorld::new(design, Clock::manual());
        let eye = Point3::new(0.62, -0.42, 0.45);
        let model = webcam("test", eye, Point3::new(0.0, 0.0, 0.24), 58.0, SIZE);
        let camera = SimCamera::new(world.clone(), model.clone(), SIZE);
        let camera = camera.with_faults(WebcamFaults::poor(1));
        let start = truth_from_below(&world, Plan::default().take_up);
        Self {
            bump: camera.bump(),
            cameras: vec![Box::new(camera)],
            world,
            model,
            start,
        }
    }

    /// Runs `watch` with everything that it needs.
    fn run(
        &mut self,
        explorer: &mut dyn Explorer,
        watch: impl FnOnce(Tools) -> Result<Watched, LearnError>,
    ) -> Result<Watched, LearnError> {
        let clock = self.world.clock().clone();
        let began = clock.now();
        let watched = watch(Tools {
            bus: &mut SimMotorBus::new(self.world.clone()),
            cameras: &mut self.cameras,
            wait: &mut |time| clock.wait(time),
            tracker: &|| Box::<ClassicTracker>::default(),
            explorer,
            progress: &mut |_| {},
            draft: &mut |_| {},
            rest: &mut |_| {},
        });
        let time = clock.now() - began;
        println!("the machine moved for {:.0} s", time.as_secs_f64());
        watched
    }

    /// A short first run that hardly moved the motor `picked`, so its joint is poorly known.
    fn learn_shortly(&mut self, picked: usize) -> Earlier {
        let plan = Plan {
            reach: 0.25,
            ..Plan::default()
        };
        let mut explorer = InformedExplorer::new(NOISE, 1);
        (explorer.most, explorer.rounds) = (0, 0);
        let mut explorer = NoWiderTurns(explorer);
        let watched = self.run(&mut explorer, |tools| watch_arm(tools, &plan));
        Earlier {
            seen: without_far_poses(&watched.unwrap().seen, picked),
            motors: self.motors(),
            ranges: vec![[f64::NEG_INFINITY, f64::INFINITY]; self.motors().len()],
        }
    }

    fn motors(&self) -> Vec<MotorId> {
        let motors = SimMotorBus::new(self.world.clone()).scan().unwrap();
        motors.into_iter().map(|motor| motor.id).collect()
    }

    fn judge(&self, seen: &Observations) -> Judgment {
        let fit = fit(seen, &find_structure(seen, NOISE), NOISE).unwrap();
        let errors = axis_errors(
            &self.world,
            std::slice::from_ref(&self.model),
            &self.start,
            &fit,
            seen,
        );
        let errors = errors.into_iter().enumerate();
        let all: Judgment = errors
            .map(|(m, error)| (error, is_known(&fit, m)))
            .collect();
        println!("{} poses", seen.motors.len());
        for (motor, (error, known)) in all.iter().enumerate() {
            let joint = fit.structure.joint_of(motor);
            let apart = joint.map_or(f64::INFINITY, |joint| fit.disagreement[joint]);
            println!(
                "  joint {}: known {known}, {error:.2} deg, parts {:.2} deg apart",
                motor + 1,
                apart.to_degrees()
            );
        }
        all
    }

    /// Learns shortly, moves the camera, and looks again at one joint. Returns the judgments
    /// before and after.
    fn look_again_at(&mut self, motor: usize) -> [Judgment; 2] {
        let earlier = self.learn_shortly(motor);
        let before = self.judge(&earlier.seen);
        let (poses, tracks) = (earlier.seen.motors.len(), earlier.seen.tracks.clone());
        let shift = Vector3::new(0.05, 0.03, 0.0);
        let turn = Vector3::new(0.02, -0.04, 0.03);
        self.bump.by(Isometry3::new(shift, turn));
        let picked = earlier.motors[motor].clone();
        let mut explorer = JointExplorer::new(&earlier, &picked, NOISE, 1).unwrap();
        let again = |tools: Tools| watch_again(tools, &Plan::default(), earlier);
        let watched = self.run(&mut explorer, again).unwrap();

        // The new data stands behind the old data, in a view of its own.
        assert_eq!((watched.views, watched.steady.len()), (vec![1], 1));
        for (old, now) in tracks.iter().zip(&watched.seen.tracks) {
            assert_eq!(old.pixels, now.pixels[..poses]);
            assert!(now.pixels[poses..].iter().all(Option::is_none));
        }
        let new = &watched.seen.tracks[tracks.len()..];
        assert!(new.len() > 50 && new.iter().all(|track| track.camera == 1));
        [before, self.judge(&watched.seen)]
    }
}

/// Drops the poses in which this motor went more than 6 degrees.
fn without_far_poses(seen: &Observations, motor: usize) -> Observations {
    let poses = 0..seen.motors.len();
    let kept: Vec<usize> = poses
        .filter(|&pose| seen.moved(pose, motor).abs() < 0.1)
        .collect();
    let of_track = |track: &Track| Track {
        camera: track.camera,
        pixels: kept.iter().map(|&pose| track.pixels[pose]).collect(),
        blur: kept.iter().map(|&pose| track.blur_at(pose)).collect(),
    };
    Observations {
        picture_sizes: seen.picture_sizes.clone(),
        motors: kept.iter().map(|&pose| seen.motors[pose].clone()).collect(),
        tracks: seen.tracks.iter().map(of_track).collect(),
    }
}

/// The camera also stands elsewhere the second time.
#[test]
fn a_second_look_shows_the_joint_and_spoils_no_other() {
    let picked = 2;
    let mut scene = Scene::new(random_arm(4, 3));
    let [before, after] = scene.look_again_at(picked);
    assert!(after[picked].1);
    assert!(after[picked].0 < 0.5 * before[picked].0);
    for ((before, was_known), (now, known)) in before.into_iter().zip(after) {
        assert!(known || !was_known);
        assert!(now < before + 0.2);
    }
}

#[test]
fn a_machine_with_other_motors_is_an_error() {
    let mut scene = Scene::new(random_arm(3, 2));
    let mut motors = scene.motors();
    motors[1] = MotorId("another".into());
    let earlier = Earlier {
        seen: Observations {
            motors: vec![vec![0.0; 2]],
            ..Observations::default()
        },
        ranges: vec![[f64::NEG_INFINITY, f64::INFINITY]; motors.len()],
        motors,
    };
    let mut explorer = JointExplorer::new(&earlier, &earlier.motors[0], NOISE, 1).unwrap();
    let again = |tools: Tools| watch_again(tools, &Plan::default(), earlier);
    let error = scene.run(&mut explorer, again).err();
    assert_eq!(error, Some(LearnError::OtherMotors));
}
