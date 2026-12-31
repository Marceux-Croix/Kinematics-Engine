//! How far the learned machine puts the ends of its branches from where they really are, in
//! millimeters, at motor positions that were not seen.
//!
//! One length is given, as a person would measure it: the distance between the two known
//! axes that are the farthest apart. An end is the followed point on the last link of a branch
//! that is the farthest from the axis of that link. The machine is moved to its real distance
//! from the camera (see `stand`): an error of it would mark a spot beside the real end.

use crate::judge::{Exam, Place, Verdict, learned_poses};
use crate::stand::{Moved, distance};
use mechanism::{CameraModel, Mechanism};
use nalgebra::{Isometry3, Point3, Vector3};

/// A line in space: a point and a direction.
type Line = (Point3<f64>, Vector3<f64>);

pub struct TipErrors {
    /// Branches whose end is known.
    pub tips: usize,
    /// The errors of all tips at all test positions, the smallest first, in millimeters.
    pub errors: Vec<f64>,
}

/// `None` when no two axes are
/// known, so that no length can be given.
pub fn tip_errors(
    exam: &Exam,
    learned: &Mechanism,
    reference: &[f64],
    cameras: &[CameraModel],
    real: &Mechanism,
    (verdicts, stands): (&[Verdict], &Place),
) -> Option<TipErrors> {
    let known = || verdicts.iter().filter(|verdict| verdict.is_known);
    let first = learned_poses(learned, reference, &vec![0.0; reference.len()]);
    let line = |machine: &Mechanism, poses: &[Isometry3<f64>], link: usize| -> Line {
        let joint = machine.joints.iter().find(|joint| joint.child.0 == link);
        let axis = joint.expect("every moving link has a joint").axis.value;
        let place = poses[link].translation.vector.into();
        (place, poses[link] * axis)
    };
    let pairs = known().flat_map(|one| known().map(move |other| (one, other)));
    let (length, seems) = pairs
        .map(|(one, other)| {
            let [a, b] = [one, other].map(|v| line(real, &exam.start.link_poses, v.link));
            let [c, d] = [one, other].map(|v| line(learned, &first, v.learned));
            (apart(a, b), apart(c, d))
        })
        .max_by(|a, b| a.0.total_cmp(&b.0))
        .filter(|(_, seems)| *seems > 0.0)?;
    let size = length / seems;
    let eye = learned.cameras[stands.camera].pose.value.inverse();
    let camera = cameras[stands.camera].pose.value;
    let moves: Vec<_> = known()
        .flat_map(|verdict| {
            let places = learned.links[verdict.learned].points.iter();
            let places: Vec<_> = places.map(|point| point.value).collect();
            let tests = exam.moves.iter().zip(&exam.poses);
            let first = &first;
            tests.flat_map(move |(moves, truth)| {
                let there = learned_poses(learned, reference, moves)[verdict.learned];
                let start = exam.start.link_poses[verdict.link];
                let real =
                    camera.inverse() * truth.link_poses[verdict.link] * start.inverse() * camera;
                let seen = move |place: Point3<f64>| Point3::from((eye * place).coords * size);
                places.clone().into_iter().map(move |place| Moved {
                    from: seen(first[verdict.learned] * place),
                    to: seen(there * place),
                    real,
                })
            })
        })
        .collect();
    let farther = distance(&moves);
    let to_world = |place: Point3<f64>| camera * ((eye * place) * size + farther);

    let millimeters = real
        .millimeters_per_unit
        .as_ref()
        .map_or(1000.0, |m| m.value);
    let is_last = |link: usize| learned.joints.iter().all(|joint| joint.parent.0 != link);
    let mut result = TipErrors {
        tips: 0,
        errors: vec![],
    };
    for verdict in known().filter(|verdict| is_last(verdict.learned)) {
        let (_, axis) = line(learned, &first, verdict.learned);
        let axis = first[verdict.learned].rotation.inverse() * axis;
        let points = learned.links[verdict.learned].points.iter();
        let away = |place: &Point3<f64>| place.coords.cross(&axis).norm();
        let tip = points.map(|point| point.value);
        let Some(tip) = tip.max_by(|a, b| away(a).total_cmp(&away(b))) else {
            continue;
        };
        let spot =
            exam.start.link_poses[verdict.link].inverse() * to_world(first[verdict.learned] * tip);
        result.tips += 1;
        for (moves, truth) in exam.moves.iter().zip(&exam.poses) {
            let there = learned_poses(learned, reference, moves)[verdict.learned] * tip;
            let miss = to_world(there) - truth.link_poses[verdict.link] * spot;
            result.errors.push(miss.norm() * millimeters);
        }
    }
    result.errors.sort_by(f64::total_cmp);
    Some(result).filter(|result| result.tips > 0)
}

/// The shortest distance between two lines.
fn apart((a, along): Line, (b, other): Line) -> f64 {
    const PARALLEL: f64 = 1e-2;
    let square = along.cross(&other);
    match square.norm() {
        // Nearly parallel lines have no clear common square.
        size if size < PARALLEL => (b - a).cross(&along).norm(),
        size => (b - a).dot(&square).abs() / size,
    }
}
