//! A small arm for tests of modules that need a finished fit but no pictures.

use crate::{
    Fit, Observations, Screw, Structure, Track,
    init::blank_fit,
    residuals::{Motions, predicted},
};
use mechanism::JointKind;
use nalgebra::{DMatrix, DVector, Matrix3, Point3, Unit, Vector3};

pub(crate) const JOINTS: usize = 5;

/// Five turning joints in a row in front of the camera. Joints 1 and 2 are parallel, joint 3 is
/// at right angles to joint 2 and meets it. Each link has eight points.
pub(crate) fn arm() -> Fit {
    let axes = [
        ([0.0, 0.0, 1.0], [0.0, 1.0, 0.0]),
        ([0.0, 0.0, 1.05], [1.0, 0.0, 0.0]),
        ([0.0, -0.15, 1.05], [1.0, 0.0, 0.0]),
        ([0.0, -0.15, 1.05], [0.0, 1.0, 0.2]),
        ([0.03, -0.27, 1.0], [0.6, 0.1, 1.0]),
    ];
    let structure = Structure {
        parent: (0..JOINTS).map(|joint| joint.checked_sub(1)).collect(),
        kinds: vec![JointKind::Rotating; JOINTS],
        drives: (0..JOINTS).map(|joint| vec![(joint, 1.0)]).collect(),
        notes: vec![None; JOINTS],
        link_of_track: (0..8 * JOINTS).map(|track| Some(track / 8)).collect(),
    };
    let seen = Observations {
        picture_sizes: vec![[1280.0, 720.0]],
        motors: vec![vec![0.0; JOINTS]],
        tracks: vec![],
    };
    let mut fit = blank_fit(&seen, &structure, 0.95, false, 0.4);
    let screw = |(through, direction): ([f64; 3], [f64; 3])| Screw {
        kind: JointKind::Rotating,
        direction: Unit::new_normalize(Vector3::from(direction)),
        through: Point3::from(through),
    };
    fit.screws = axes.into_iter().map(screw).collect();
    fit.points = (0..8 * JOINTS)
        .map(|track| {
            let corner = Vector3::from_fn(|axis, _| ((track >> axis & 1) as f64 - 0.5) * 0.04);
            Some(fit.screws[track / 8].through + corner + Vector3::new(0.0, -0.05, 0.0))
        })
        .collect();
    fit
}

/// What the camera sees of the arm in 40 poses. `shift` tells how far (pixels) a track is off, from
/// its number and the turn of the last joint as a share of the largest one.
pub(crate) fn pictures(fit: &Fit, shift: impl Fn(usize, f64) -> [f64; 2]) -> Observations {
    let turn = |pose: usize, joint: usize| 0.5 * ((pose * 7 + joint * 3) as f64).sin();
    let mut motors = vec![vec![0.0; JOINTS]];
    motors.extend((1..40).map(|pose| (0..JOINTS).map(|joint| turn(pose, joint)).collect()));
    let mut seen = Observations {
        picture_sizes: vec![[1280.0, 720.0]],
        tracks: vec![Track::new(0, vec![]); fit.points.len()],
        motors,
    };
    let farthest = seen.motors.iter().map(|m| m[JOINTS - 1].abs());
    let farthest = farthest.fold(0.0, f64::max);
    let motions = Motions::new(fit, &seen);
    let of_track = |track: usize| {
        let pixels = (0..seen.motors.len()).map(|pose| {
            let place = predicted(fit, &seen, &motions, track, pose)?;
            let [x, y] = shift(track, seen.motors[pose][JOINTS - 1] / farthest);
            Some([place.x + x, place.y + y])
        });
        Track::new(0, pixels.collect())
    };
    seen.tracks = (0..fit.points.len()).map(of_track).collect();
    seen
}

/// The place of the spot on the last link that touches things, at the reference pose.
pub(crate) const SPOT: Point3<f64> = Point3::new(0.05, -0.35, 1.02);

/// Returns positions of the joints in which `SPOT` is always at one place.
pub(crate) fn on_mark(fit: &Fit, count: usize) -> Vec<Vec<f64>> {
    let mark = place(fit, &MIDDLE);
    let reach = |touch: usize| reached(fit, start(touch), mark, &Matrix3::identity());
    (0..count).map(reach).collect()
}

/// Returns positions of the joints in which `SPOT` is always on one slanted plane.
pub(crate) fn on_surface(fit: &Fit, count: usize) -> Vec<Vec<f64>> {
    let normal = Vector3::new(0.2, 1.0, -0.3).normalize();
    let across = normal * normal.transpose();
    let reach = |touch: usize| reached(fit, start(touch), place(fit, &MIDDLE), &across);
    (0..count).map(reach).collect()
}

const MIDDLE: [f64; JOINTS] = [0.1, 0.2, -0.3, 0.1, 0.2];

fn start(touch: usize) -> Vec<f64> {
    let turn = |joint: usize| 0.6 * ((touch * 7 + joint * 3 + 1) as f64).sin();
    (0..JOINTS).map(turn).collect()
}

/// Returns the place of `SPOT` at the given positions of the joints.
fn place(fit: &Fit, pose: &[f64]) -> Point3<f64> {
    let poses = Observations {
        motors: vec![vec![0.0; JOINTS], pose.to_vec()],
        ..Default::default()
    };
    Motions::new(fit, &poses).link(1, JOINTS - 1) * SPOT
}

/// Moves the joints from `pose` until `SPOT` is at `goal`, as far as `counts` sees a difference.
fn reached(fit: &Fit, mut pose: Vec<f64>, goal: Point3<f64>, counts: &Matrix3<f64>) -> Vec<f64> {
    for _ in 0..60 {
        let here = place(fit, &pose);
        let columns: Vec<Vector3<f64>> = (0..JOINTS)
            .map(|joint| {
                let mut moved = pose.clone();
                moved[joint] += 1e-6;
                counts * (place(fit, &moved) - here) / 1e-6
            })
            .collect();
        let effect = DMatrix::from_fn(3, JOINTS, |row, column| columns[column][row]);
        let square = &effect * effect.transpose() + DMatrix::identity(3, 3) * 1e-9;
        let miss = DVector::from_column_slice((counts * (goal - here)).as_slice());
        let change = effect.transpose() * square.cholesky().unwrap().solve(&miss);
        let share = (0.3 / change.amax().max(1e-12)).min(1.0);
        for (position, change) in pose.iter_mut().zip(change.iter()) {
            *position += share * change;
        }
    }
    let miss = counts * (goal - place(fit, &pose));
    assert!(miss.norm() < 1e-8, "the arm cannot touch it");
    pose
}
