//! Three 30-second clips of the simulated arm in motion, seen by a poor webcam. The
//! points of the tracker must stay on the right part of the arm all the time.

use device::{Camera, Frame, MotorBus};
use mechanism::JointId;
use nalgebra::Point3;
use sim::*;
use std::time::Duration;
use vision::{ClassicTracker, Gray, Tracker, average};

const SIZE: [u32; 2] = [1280, 720];
const PICTURES_A_SECOND: usize = 15;
const SECONDS: usize = 30;
/// Share of the followed points that must lie on the right part.
const ON_THE_RIGHT_PART: f64 = 0.95;
/// Share of the visible points that must be followed, on average.
const FOLLOWED: f64 = 0.3;
const JOINTS: usize = 6;

/// Every joint swings at its own pace and is back at its start at the end.
fn swing(joint: usize, time: f64) -> f64 {
    const SWINGS: [f64; JOINTS] = [2.0, 3.0, 4.0, 5.0, 3.0, 4.0];
    const REACH: [f64; JOINTS] = [0.45, 0.30, 0.35, 0.40, 0.40, 0.45];
    REACH[joint] * (std::f64::consts::TAU * SWINGS[joint] * time / SECONDS as f64).sin()
}

fn picture(frame: &Frame) -> Gray {
    average(std::slice::from_ref(frame))
}

fn watch(design: ArmDesign, faults: WebcamFaults) {
    let world = SimWorld::new(design, Clock::manual());
    let eye = Point3::new(0.62, -0.42, 0.45);
    let model = webcam("clip", eye, Point3::new(0.0, 0.0, 0.24), 58.0, SIZE);
    let mut camera = SimCamera::new(world.clone(), model.clone(), SIZE).with_faults(faults);
    // With the motors off, the joints can be placed as a hand would.
    let mut bus = SimMotorBus::new(world.clone());
    for motor in bus.scan().unwrap() {
        bus.set_torque(&motor.id, false).unwrap();
    }
    let start = world.truth().joints;
    let mut look = |time: f64| {
        for (joint, from) in start.iter().enumerate() {
            world.push_joint(JointId(joint), from + swing(joint, time));
        }
        world.clock().wait(Duration::from_millis(1));
        (picture(&camera.capture().unwrap()), world.truth().joints)
    };
    let (first, joints) = look(0.0);
    let moving: Vec<Gray> = (1..=8)
        .map(|index| look(0.7 * f64::from(index)).0)
        .collect();

    let mut tracker = ClassicTracker::default();
    let places = tracker.start(first, &moving);
    let spots = surface_points(world.design(), 4000, 9);
    let size = SIZE.map(f64::from);
    let true_places = |joints: &[f64]| see_points(world.design(), &model, size, joints, &spots);
    let nearest = |place: &[f64; 2], seen: &[Option<[f64; 2]>]| {
        let away = |s: usize| seen[s].map(|p| (p[0] - place[0]).hypot(p[1] - place[1]));
        let near = (0..spots.len()).filter_map(|s| Some((away(s)?, s)));
        near.min_by(|a, b| a.0.total_cmp(&b.0))
    };
    let seen = true_places(&joints);
    let spot_of: Vec<Option<usize>> = places
        .iter()
        .map(|place| nearest(place, &seen).filter(|(away, _)| *away < 2.0))
        .map(|near| near.map(|(_, spot)| spot))
        .collect();
    println!(
        "{} points, {} on the arm",
        places.len(),
        spot_of.iter().flatten().count()
    );

    let (mut visible, mut followed, mut right, mut close) = (0, 0, 0, 0);
    for index in 1..=SECONDS * PICTURES_A_SECOND {
        let (picture, joints) = look(index as f64 / PICTURES_A_SECOND as f64);
        let now = tracker.next(picture);
        if index % PICTURES_A_SECOND != 0 {
            continue;
        }
        let seen = true_places(&joints);
        let mut second = [0; 4];
        for (spot, now) in spot_of.iter().zip(&now) {
            let Some(spot) = *spot else { continue };
            second[0] += usize::from(seen[spot].is_some());
            let Some(now) = now else { continue };
            second[1] += 1;
            // The part that is really at the place where the tracker puts the point.
            let there = nearest(now, &seen).filter(|(away, _)| *away < 5.0);
            second[2] += usize::from(there.is_some_and(|(_, s)| spots[s].link == spots[spot].link));
            let miss = |truth: [f64; 2]| (now[0] - truth[0]).hypot(now[1] - truth[1]);
            second[3] += usize::from(seen[spot].is_some_and(|truth| miss(truth) < 5.0));
        }
        println!(
            "second {:2}: visible, followed, right part, right place {second:?}",
            index / PICTURES_A_SECOND
        );
        visible += second[0];
        followed += second[1];
        right += second[2];
        close += second[3];
    }
    let share = |part: usize, all: usize| part as f64 / all as f64;
    println!(
        "followed {:.3} of the visible; {:.3} on the right part, {:.3} at the right place",
        share(followed, visible),
        share(right, followed),
        share(close, followed)
    );
    assert!(share(right, followed) >= ON_THE_RIGHT_PART);
    assert!(share(followed, visible) >= FOLLOWED);
}

#[test]
fn points_stay_on_their_part_in_room_light() {
    watch(desktop_arm(), WebcamFaults::poor(21));
}

#[test]
fn points_stay_on_their_part_on_a_full_desk() {
    let clutter = desk_clutter(23, 40);
    watch(
        ArmDesign {
            clutter,
            ..desktop_arm()
        },
        WebcamFaults::poor(23),
    );
}
