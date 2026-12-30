//! Pairs each followed pixel with the pixel where the same spot of the surface really was.

use crate::surface::{Place, first_hit};
use estimator::Observations;
use mechanism::{CameraModel, Lens, link_poses};
use nalgebra::{Isometry3, Point3, Vector2, Vector3};
use sim::{Mesh, SimWorld, Truth};
use std::thread;

/// One followed pixel, compared with the truth.
#[derive(Clone, Copy)]
pub struct Sighting {
    pub track: usize,
    pub pose: usize,
    pub link: usize,
    pub blur: f64,
    /// Where the spot really was.
    pub truth: Vector2<f64>,
    /// The followed pixel minus the true one.
    pub error: Vector2<f64>,
    /// How far the spot really moved in the picture since the first pose.
    pub moved: Vector2<f64>,
    /// Angle between the surface and a surface that faces the camera, in degrees, in the
    /// first pose and in this one.
    pub slant: [f64; 2],
    /// How far the link turned since the first pose, in degrees.
    pub turned: f64,
    /// Distance in pixels to the nearest place in the first picture where the arm ends or
    /// another link begins.
    pub edge: f64,
    /// Something else on the arm was in front of the spot.
    pub hidden: bool,
}

/// The farthest edge that is looked for, in pixels.
const FARTHEST_EDGE: i32 = 24;

/// Compares every followed pixel of the first camera with the truth. Tracks that did not
/// start on the arm are left out.
pub fn compare(
    seen: &Observations,
    world: &SimWorld,
    camera: &CameraModel,
    start: &Truth,
) -> Vec<Sighting> {
    let design = &world.design().mechanism;
    let mesh = world.design().mesh.as_ref().expect("an arm with a shape");
    let poses: Vec<Vec<Isometry3<f64>>> = (0..seen.motors.len())
        .map(|pose| {
            let joints = start.joints.iter().enumerate();
            let joints: Vec<f64> = joints
                .map(|(j, at)| at + design.actuation.terms[j].ratio * seen.moved(pose, j))
                .collect();
            link_poses(design, &joints).expect("a valid design")
        })
        .collect();
    let tracks: Vec<usize> = (0..seen.tracks.len())
        .filter(|&track| seen.tracks[track].camera == 0)
        .collect();
    let workers = thread::available_parallelism().map_or(4, usize::from);
    let share = tracks.len().div_ceil(workers).max(1);
    thread::scope(|scope| {
        let parts: Vec<_> = tracks
            .chunks(share)
            .map(|part| {
                let poses = &poses;
                scope.spawn(move || {
                    let one = |&track: &usize| of_track(seen, track, mesh, poses, camera);
                    part.iter().flat_map(one).collect::<Vec<_>>()
                })
            })
            .collect();
        parts
            .into_iter()
            .flat_map(|part| part.join().expect("plain arithmetic"))
            .collect()
    })
}

/// All sightings of one track.
fn of_track(
    seen: &Observations,
    track: usize,
    mesh: &Mesh,
    poses: &[Vec<Isometry3<f64>>],
    camera: &CameraModel,
) -> Vec<Sighting> {
    let own = &seen.tracks[track];
    let eye = Point3::from(camera.pose.value.translation.vector);
    let look = |pixel: Vector2<f64>, pose: usize| {
        first_hit(mesh, &poses[pose], &eye, &line_of_sight(camera, pixel))
    };
    let Some(first) = own.pixels[0].map(Vector2::from) else {
        return vec![];
    };
    let Some(spot) = look(first, 0) else {
        return vec![];
    };
    let edge = edge_distance(&spot, |beside| look(first + beside, 0));
    let slant = |pose: usize| {
        let link = poses[pose][spot.link];
        let toward_eye = (eye - link * spot.point).normalize();
        let facing = (link * spot.normal).dot(&toward_eye).abs().min(1.0);
        facing.acos().to_degrees()
    };
    let compare = |pose: usize| {
        let pixel = own.pixels[pose].map(Vector2::from)?;
        let link = poses[pose][spot.link];
        let place = link * spot.point;
        let truth = camera.project(&place)?.coords;
        let ray = place - eye;
        let front = first_hit(mesh, &poses[pose], &eye, &ray);
        let turn = poses[0][spot.link].rotation.inverse() * link.rotation;
        Some(Sighting {
            track,
            pose,
            link: spot.link,
            blur: own.blur_at(pose),
            truth,
            error: pixel - truth,
            moved: truth - first,
            slant: [slant(0), slant(pose)],
            turned: turn.angle().to_degrees(),
            edge,
            hidden: front.is_some_and(|front| front.distance < 0.995),
        })
    };
    (1..seen.motors.len()).filter_map(compare).collect()
}

/// The direction in the root frame that the camera sees at a pixel.
fn line_of_sight(camera: &CameraModel, pixel: Vector2<f64>) -> Vector3<f64> {
    let lens: &Lens = &camera.lens.value;
    let bent = (pixel - Vector2::from(lens.center)) / lens.focal;
    let mut straight = bent;
    // The bend is small, so repeating this converges quickly.
    for _ in 0..30 {
        let squared = straight.norm_squared();
        straight = bent / (1.0 + squared * (lens.radial[0] + squared * lens.radial[1]));
    }
    camera.pose.value * Vector3::new(straight.x, straight.y, 1.0)
}

/// Looks outward in 8 directions for the end of the link, in steps of 3 pixels.
fn edge_distance(spot: &Place, look: impl Fn(Vector2<f64>) -> Option<Place>) -> f64 {
    const DIRECTIONS: i32 = 8;
    let rings = (3..=FARTHEST_EDGE).step_by(3);
    let ends = |ring: &i32| {
        (0..DIRECTIONS).any(|side| {
            let angle = f64::from(side) * std::f64::consts::TAU / f64::from(DIRECTIONS);
            let beside = Vector2::new(angle.cos(), angle.sin()) * f64::from(*ring);
            look(beside).is_none_or(|place| place.link != spot.link)
        })
    };
    rings
        .into_iter()
        .find(ends)
        .map_or(f64::INFINITY, f64::from)
}
