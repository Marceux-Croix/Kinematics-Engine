//! Three 30-second clips of arms with their true shape, seen by a poor webcam while every
//! joint swings. The followed points must stay on the right part of the arm all the time.

use device::{Camera, Frame, MotorBus};
use mechanism::JointId;
use nalgebra::{Isometry3, Point3};
use neural::{Model, NeuralTracker, TrackerFiles};
use sim::*;
use std::{path::Path, sync::Arc, time::Duration};
use vision::{Gray, Tracker, average};

const SIZE: [u32; 2] = [1280, 720];
const PICTURES_A_SECOND: usize = 15;
const SECONDS: usize = 30;
/// The tracker gets one of so many pictures.
const EVERY: usize = 5;
/// Share of the followed points that must lie on the right part.
const ON_THE_RIGHT_PART: f64 = 0.95;
/// Share of the visible points that must be followed, on average.
const FOLLOWED: f64 = 0.3;
const JOINTS: usize = 6;
/// A point sits on the outline as often as inside it, so a part within this many pixels
/// counts as being there.
const NEAR: i32 = 5;

/// Turn of each joint alone, to both sides, that shows the tracker where the arm is.
const FIRST_TURN: f64 = 0.18;

/// Every joint swings at its own pace and is back at its start at the end.
fn swing(joint: usize, time: f64) -> f64 {
    const SWINGS: [f64; JOINTS] = [2.0, 3.0, 4.0, 5.0, 3.0, 4.0];
    0.45 * (std::f64::consts::TAU * SWINGS[joint] * time / SECONDS as f64).sin()
}

fn picture(frame: &Frame) -> Gray {
    average(std::slice::from_ref(frame))
}

/// What is really at each pixel.
struct View(Vec<Option<Hit>>);

impl View {
    /// Everything on the arm close to a place, nearest first.
    fn around(&self, place: [f64; 2]) -> Vec<([i32; 2], Hit)> {
        let [x, y] = place.map(|value| value as i32);
        let offsets = (-NEAR..=NEAR).flat_map(|b| (-NEAR..=NEAR).map(move |a| [a, b]));
        let mut found: Vec<_> = offsets
            .filter(|[a, b]| a * a + b * b <= NEAR * NEAR)
            .filter_map(|[a, b]| {
                let [column, row] = [x + a, y + b];
                let inside =
                    (0..SIZE[0] as i32).contains(&column) && (0..SIZE[1] as i32).contains(&row);
                let hit = inside.then(|| self.0[(row * SIZE[0] as i32 + column) as usize])??;
                Some((a * a + b * b, [column, row], hit))
            })
            .collect();
        found.sort_by_key(|(away, ..)| *away);
        found
            .into_iter()
            .map(|(_, pixel, hit)| (pixel, hit))
            .collect()
    }
}

/// A followed point: its link, and its place in the frame of that link.
type Spot = (usize, Point3<f64>);

fn watch(tracker: &mut dyn Tracker, arm: &str, scene: Scene, place: [f64; 3], seed: u64) {
    let design = ArmDesign {
        scene,
        ..design_by_name(arm).unwrap()
    };
    let world = SimWorld::new(design, Clock::manual());
    let model = webcam_around(&world, place, 55.0, SIZE);
    let mut camera =
        SimCamera::new(world.clone(), model.clone(), SIZE).with_faults(WebcamFaults::poor(seed));
    // With the motors off, the joints can be placed as a hand would.
    let mut bus = SimMotorBus::new(world.clone());
    for motor in bus.scan().unwrap() {
        bus.set_torque(&motor.id, false).unwrap();
    }
    let start = world.truth().joints;
    let mut look = |turns: [f64; JOINTS]| -> (Gray, View, Vec<Isometry3<f64>>) {
        for ((joint, from), turn) in start.iter().enumerate().zip(turns) {
            world.push_joint(JointId(joint), from + turn);
        }
        world.clock().wait(Duration::from_millis(66));
        let taken = picture(&camera.capture().unwrap());
        let view = View(camera.true_hits().unwrap());
        (taken, view, world.truth().link_poses)
    };
    let (first, view, poses) = look([0.0; JOINTS]);
    let moving: Vec<Gray> = (0..JOINTS)
        .flat_map(|joint| [FIRST_TURN, -FIRST_TURN].map(|turn| (joint, turn)))
        .map(|(joint, turn)| {
            let mut turns = [0.0; JOINTS];
            turns[joint] = turn;
            look(turns).0
        })
        .collect();

    let lens = &model.lens.value;
    let spot_at = |place: &[f64; 2]| -> Option<Spot> {
        let ([x, y], hit) = *view.around(*place).first()?;
        // A mark farther from the arm is on the table, for example the edge of a shadow.
        let middle = [x, y].map(|value| f64::from(value) + 0.5);
        if (middle[0] - place[0]).hypot(middle[1] - place[1]) > 2.0 {
            return None;
        }
        // The lens bends the picture a little, so the ray is found by trying.
        let mut flat = [0.0, 0.0];
        for _ in 0..10 {
            let seen = lens.project(&Point3::new(flat[0], flat[1], 1.0))?;
            flat[0] += (f64::from(x) + 0.5 - seen.x) / lens.focal;
            flat[1] += (f64::from(y) + 0.5 - seen.y) / lens.focal;
        }
        let depth = f64::from(hit.depth);
        let there = model.pose.value * Point3::new(flat[0] * depth, flat[1] * depth, depth);
        Some((hit.link, poses[hit.link].inverse() * there))
    };
    let places = tracker.start(first, &moving);
    let spots: Vec<Option<Spot>> = places.iter().map(spot_at).collect();

    let (mut visible, mut followed, mut right) = (0, 0, 0);
    for index in 1..=SECONDS * PICTURES_A_SECOND {
        let time = index as f64 / PICTURES_A_SECOND as f64;
        let (picture, view, poses) = look(std::array::from_fn(|joint| swing(joint, time)));
        if index % EVERY != 0 {
            continue;
        }
        let now = tracker.next(picture);
        if index % PICTURES_A_SECOND != 0 {
            continue;
        }
        for (spot, now) in spots.iter().zip(&now) {
            let Some((link, point)) = spot else { continue };
            let on_link = |place: [f64; 2]| view.around(place).iter().any(|(_, h)| h.link == *link);
            let truth = model.project(&(poses[*link] * point));
            visible += usize::from(truth.is_some_and(|truth| on_link([truth.x, truth.y])));
            if let Some(now) = now {
                followed += 1;
                right += usize::from(on_link(now.place));
            }
        }
    }
    let share = |part: usize, all: usize| part as f64 / all as f64;
    println!(
        "{arm}: {} points, {:.3} of the visible followed, {:.3} on the right part",
        places.len(),
        share(followed, visible),
        share(right, followed)
    );
    assert!(share(right, followed) >= ON_THE_RIGHT_PART);
    assert!(share(followed, visible) >= FOLLOWED);
}

fn watch_with_the_usual_tracker(arm: &str, scene: Scene, place: [f64; 3], seed: u64) {
    let folder = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../models/locotrack");
    let files = TrackerFiles::in_folder(&folder).expect("run scripts/get-runtime first");
    let model = Arc::new(Model::load(&files).unwrap());
    let fault = Arc::default();
    let tracker = &mut NeuralTracker::new(model, Arc::clone(&fault));
    watch(tracker, arm, scene, place, seed);
    assert_eq!(*fault.lock().unwrap(), None);
}

#[test]
fn points_stay_on_their_part_of_a_small_black_arm() {
    watch_with_the_usual_tracker("so101", Scene::Plain, [20.0, 25.0, 2.0], 21);
}

#[test]
fn points_stay_on_their_part_of_a_smooth_white_arm() {
    watch_with_the_usual_tracker("cr10+gripper", Scene::Wood, [200.0, 25.0, 2.0], 22);
}

#[test]
fn points_stay_on_their_part_on_a_full_desk() {
    watch_with_the_usual_tracker("so101", Scene::FullDesk, [110.0, 25.0, 2.0], 23);
}
