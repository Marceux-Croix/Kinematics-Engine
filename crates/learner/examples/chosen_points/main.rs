//! Tells how many of the points that the program chooses lie on a simulated arm, without a
//! learning run. It takes about ten seconds.
//!
//! `chosen_points <arm> <scene> <direction> <height> <distance> <view> <seed>`: the words mean
//! the same as for `scene_trial`, and the variables `WIDTH` and `SOFT` do too.
//!
//! The arm swings each motor as in a learning run, and the points are chosen from these
//! pictures. A line of sight through each point then shows whether the true arm is there. The
//! output is one line: the points beside the arm, and for each link the clear and the plain ones.
//!
//! When the variable `PICTURE` names a file, the first picture goes there in the PPM format.
//! Points on the arm are green in it, and the others are red.

// This tool uses only a part of both files.
#[allow(dead_code)]
#[path = "../../tests/common/mod.rs"]
mod common;
#[allow(dead_code)]
#[path = "../track_errors/surface.rs"]
mod surface;

use common::truth_from_below;
use learner::{Explorer, InformedExplorer, Plan, Tools, watch_arm};
use mechanism::{CameraModel, Lens, link_poses};
use nalgebra::{Isometry3, Point3, Vector2, Vector3};
use sim::*;
use std::{env, fs, process};
use surface::first_hit;
use vision::{Gray, Seen, Tracker, center, pick_plain_points, pick_points};

const USUAL_WIDTH: u32 = 1280;

fn main() {
    let words: Vec<String> = env::args().skip(1).collect();
    let [arm, scene, numbers @ ..] = &words[..] else {
        panic!("name the arm, the scene and five numbers");
    };
    let numbers: Vec<f64> = numbers
        .iter()
        .map(|n| n.parse().expect("a number"))
        .collect();
    let [direction, height, distance, view, seed] = numbers[..] else {
        panic!("five numbers: direction, height, distance, view and seed");
    };
    let design = ArmDesign {
        scene: Scene::by_name(scene).expect("a known scene"),
        ..design_by_name(arm).expect("a known arm")
    };
    let width = env::var("WIDTH").map_or(USUAL_WIDTH, |width| width.parse().expect("a width"));
    let size = [width, width * 9 / 16];
    let world = SimWorld::new(design, Clock::manual());
    let model = webcam_around(&world, [direction, height, distance], view, size);
    let mut faults = WebcamFaults::poor(seed as u64);
    if env::var_os("SOFT").is_some() {
        faults = faults.with_smaller_pixels(f64::from(width) / f64::from(USUAL_WIDTH));
    }
    let camera = SimCamera::new(world.clone(), model.clone(), size).with_faults(faults);
    let plan = Plan::default();
    let start = truth_from_below(&world, plan.take_up);
    let poses = link_poses(&world.design().mechanism, &start.joints).expect("a valid design");
    let clock = world.clock().clone();
    let name = words.join(" ");
    let judge = || -> Box<dyn Tracker + Send> {
        Box::new(Judge {
            name: name.clone(),
            world: world.clone(),
            camera: model.clone(),
            poses: poses.clone(),
        })
    };
    let explorer: &mut dyn Explorer = &mut InformedExplorer::new(0.4, 1);
    let tools = Tools {
        bus: &mut SimMotorBus::new(world.clone()),
        cameras: &mut [Box::new(camera)],
        wait: &mut |time| clock.wait(time),
        tracker: &judge,
        explorer,
        progress: &mut |_| {},
        draft: &mut |_| {},
        rest: &mut |_| {},
    };
    // The judge ends the program.
    if let Err(error) = watch_arm(tools, &plan) {
        println!("{name}: {error}");
    }
}

/// Takes the place of a tracker. It chooses the points as the neural tracker does, judges them
/// and ends the program.
struct Judge {
    name: String,
    world: SimWorld,
    camera: CameraModel,
    poses: Vec<Isometry3<f64>>,
}

impl Tracker for Judge {
    fn start(&mut self, first: Gray, moving: &[Gray]) -> Vec<[f64; 2]> {
        let clear_points = pick_points(&first, moving);
        let plain_points = pick_plain_points(&first, moving, &clear_points);
        let count = |points: &[[f32; 2]]| {
            let mut of_link = vec![0; self.poses.len()];
            let mut beside = 0;
            for point in points {
                match self.link_at(center(*point)) {
                    Some(link) => of_link[link] += 1,
                    None => beside += 1,
                }
            }
            (beside, of_link)
        };
        let ((clear_beside, clear), (plain_beside, plain)) =
            (count(&clear_points), count(&plain_points));
        if let Some(file) = env::var_os("PICTURE") {
            let points = [clear_points, plain_points].concat();
            fs::write(file, self.picture(&first, &points)).expect("a file that can be written");
        }
        let name = &self.name;
        println!("{name}: beside {clear_beside}+{plain_beside}, clear {clear:?}, plain {plain:?}");
        process::exit(0);
    }

    fn next(&mut self, _: Gray) -> Vec<Option<Seen>> {
        vec![]
    }

    fn restart(&mut self) {}
}

impl Judge {
    /// The picture with a small square at each point, as a PPM file.
    fn picture(&self, first: &Gray, points: &[[f32; 2]]) -> Vec<u8> {
        let mut colors: Vec<[u8; 3]> = first.values.iter().map(|v| [*v as u8; 3]).collect();
        for point in points {
            let color = match self.link_at(center(*point)) {
                Some(_) => [0, 200, 0],
                None => [255, 0, 0],
            };
            let [x, y] = point.map(|at| at as usize);
            for row in y - 2..=y + 2 {
                colors[row * first.width + x - 2..=row * first.width + x + 2].fill(color);
            }
        }
        let head = format!("P6\n{} {}\n255\n", first.width, first.height);
        [head.into_bytes(), colors.concat()].concat()
    }

    /// The link that the camera sees at a pixel.
    fn link_at(&self, pixel: [f64; 2]) -> Option<usize> {
        let lens: &Lens = &self.camera.lens.value;
        // The simulated lens bends the picture so little that it moves no point off the arm.
        let straight = (Vector2::from(pixel) - Vector2::from(lens.center)) / lens.focal;
        let ray = self.camera.pose.value * Vector3::new(straight.x, straight.y, 1.0);
        let eye = Point3::from(self.camera.pose.value.translation.vector);
        let mesh = self.world.design().mesh.as_ref()?;
        first_hit(mesh, &self.poses, &eye, &ray).map(|place| place.link)
    }
}
