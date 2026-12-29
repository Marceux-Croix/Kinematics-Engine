//! Turns a finished fit into a mechanism with uncertainties.

use crate::{
    Fit, Observations, Pin,
    model::{CAMERA_SIZE, ONLY_SLIDES},
    residuals::Motions,
    upright::upward,
};
use mechanism::{
    ActuationTerm, Actuator, CameraModel, Drive, Joint, JointId, JointKind, Learned, Link, LinkId,
    LoopClosure, Mechanism, MotorAddress,
};
use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};

/// A camera that sees fewer points of the arm than this has no known place.
const FEWEST_POINTS: usize = 8;

/// The root frame has its origin on the first joint's axis and z up. Joint
/// positions count from the reference pose, and each range covers
/// only positions that the arm has already visited. Lengths have no unit until
/// the user gives one known length. A motor that moves nothing that a camera sees has no
/// joint, and a note says so.
pub fn to_mechanism(fit: &Fit, seen: &Observations, motors: &[MotorAddress]) -> Mechanism {
    let seen = &fit.structure.as_joints(seen);
    let root = root_frame(fit);
    let to_root = root.inverse();
    let anchors: Vec<Point3<f64>> = (0..fit.screws.len()).map(|m| anchor(fit, m)).collect();

    let frame_of =
        |motor: usize| Isometry3::from_parts(anchors[motor].coords.into(), root.rotation);
    let mut mechanism = Mechanism {
        links: vec![Link {
            name: "base".into(),
            points: vec![],
            shape: vec![],
        }],
        ..Default::default()
    };
    for joint in 0..fit.screws.len() {
        let parent = fit.structure.parent[joint];
        let parent_frame = parent.map_or(root, frame_of);
        let points = fit.points.iter().zip(&fit.structure.link_of_track);
        let points = points
            .filter(|(_, link)| **link == Some(joint))
            .filter_map(|(point, _)| *point)
            .map(|point| Learned::estimated(frame_of(joint).inverse_transform_point(&point), 0.0));
        let [tilt, shift] = screw_deviation(fit, joint);
        let origin = parent_frame.inv_mul(&frame_of(joint));
        let axis = to_root * fit.screws[joint].direction.into_inner();
        let axis = match fit.doubt(joint) {
            Some(reason) => Learned::unknown(axis, reason),
            None => Learned::estimated(axis, tilt.max(fit.disagreement[joint])),
        };
        let points: Vec<_> = points.collect();
        let next = (0..fit.screws.len()).filter(|&m| fit.structure.parent[m] == Some(joint));
        let ends: Vec<Point3<f64>> = next
            .map(|m| frame_of(joint).inverse_transform_point(&anchors[m]))
            .collect();
        mechanism.links.push(Link {
            name: format!("link {}", joint + 1),
            shape: rough_shape(&points, ends),
            points,
        });
        if !fit.is_passive(joint) {
            let offset = -fit.ratios[joint] * seen.motors[0][joint];
            let offsets = &mut mechanism.actuation.joint_offsets;
            offsets.insert(JointId(joint), offset);
        }
        mechanism.joints.push(Joint {
            name: format!("joint {}", joint + 1),
            parent: LinkId(parent.map_or(0, |parent| parent + 1)),
            child: LinkId(joint + 1),
            kind: kind(fit, joint),
            origin: Learned::estimated(origin, shift),
            axis,
            range: Learned::unknown(visited(fit, seen, joint), "the limits are not measured yet"),
            drive: match fit.is_passive(joint) {
                true => Drive::Passive,
                false => Drive::Active,
            },
        });
        for (driver, share) in &fit.structure.drives[joint] {
            mechanism.actuation.terms.push(ActuationTerm {
                motor: motors[*driver].clone(),
                joint: JointId(joint),
                ratio: fit.ratios[joint] * share,
            });
        }
    }
    mechanism.loops = fit
        .pins
        .iter()
        .map(|pin| closure(pin, frame_of, root))
        .collect();
    for (address, note) in motors.iter().zip(&fit.structure.notes) {
        mechanism.actuators.push(Actuator {
            address: address.clone(),
            reports_position: true,
            reports_load: false,
            torque_limit: None,
            speed_limit: None,
        });
        if let Some(note) = note {
            mechanism
                .motor_notes
                .insert(address.clone(), (*note).into());
        }
    }
    mechanism.cameras = (0..fit.lenses.len())
        .map(|camera| {
            let pose = to_root * fit.to_camera[camera].inverse();
            let used = (0..seen.tracks.len())
                .filter(|&track| seen.tracks[track].camera == camera && fit.uses(track));
            let sees_enough = used.count() >= FEWEST_POINTS;
            let reason = "this camera sees too little of the machine";
            let lens = fit.lenses[camera];
            CameraModel {
                name: format!("camera {}", camera + 1),
                lens: if sees_enough {
                    Learned::estimated(lens, focal_deviation(fit, camera))
                } else {
                    Learned::unknown(lens, reason)
                },
                pose: if sees_enough {
                    Learned::estimated(pose, 0.0)
                } else {
                    Learned::unknown(pose, reason)
                },
            }
        })
        .collect();
    mechanism
}

/// The kind of a joint is no surer than its axis. Only a machine that slides everywhere has
/// known kinds without known directions.
fn kind(fit: &Fit, joint: usize) -> Learned<JointKind> {
    let kind = fit.screws[joint].kind;
    match fit.doubt(joint) {
        Some(reason) if reason != ONLY_SLIDES => Learned::unknown(kind, reason),
        _ => Learned::estimated(kind, 0.0),
    }
}

/// The pin of a loop in the frames of its two links, with z along its axis.
fn closure(
    pin: &Pin,
    frame_of: impl Fn(usize) -> Isometry3<f64>,
    root: Isometry3<f64>,
) -> LoopClosure {
    let turn = UnitQuaternion::rotation_between(&Vector3::z_axis(), &pin.axis.direction)
        .unwrap_or_else(|| UnitQuaternion::from_scaled_axis(Vector3::x() * std::f64::consts::PI));
    let place = Isometry3::from_parts(pin.axis.through.coords.into(), turn);
    let pose_on = |link: Option<usize>| link.map_or(root, &frame_of).inv_mul(&place);
    let id = |link: Option<usize>| LinkId(link.map_or(0, |link| link + 1));
    let [a, b] = pin.links;
    LoopClosure {
        link_a: id(a),
        pose_a: pose_on(a),
        link_b: id(b),
        pose_b: pose_on(b),
        hinged: true,
    }
}

/// Lowest and highest joint position in the pictures.
fn visited(fit: &Fit, seen: &Observations, joint: usize) -> [f64; 2] {
    let closed = Motions::new(fit, seen).loops;
    let position = |pose: usize| match closed.get(pose) {
        Some(closed) => closed.positions[joint],
        None => fit.ratios[joint] * seen.moved(pose, joint),
    };
    (0..seen.motors.len())
        .map(position)
        .fold([0.0, 0.0], |[low, high], at| [low.min(at), high.max(at)])
}

/// Capsules from the joint to each next joint, or to the farthest point when no
/// joint follows. The radius is the usual distance of the points.
fn rough_shape(
    points: &[Learned<Point3<f64>>],
    mut ends: Vec<Point3<f64>>,
) -> Vec<(Point3<f64>, Point3<f64>, f64)> {
    let start = Point3::origin();
    if points.is_empty() {
        return vec![];
    }
    if ends.is_empty() {
        let middle = points.iter().map(|p| p.value.coords).sum::<Vector3<f64>>();
        let along = middle.normalize();
        let reach = points.iter().map(|p| p.value.coords.dot(&along));
        ends.push((along * reach.fold(0.0, f64::max)).into());
    }
    ends.into_iter()
        .map(|end| {
            let along = (end - start).try_normalize(1e-9).unwrap_or(Vector3::z());
            let mut away: Vec<f64> = points
                .iter()
                .map(|p| (p.value.coords - along * p.value.coords.dot(&along)).norm())
                .collect();
            away.sort_by(f64::total_cmp);
            (start, end, away[away.len() / 2])
        })
        .collect()
}

fn root_frame(fit: &Fit) -> Isometry3<f64> {
    let first = (0..fit.screws.len())
        .find(|&motor| fit.structure.parent[motor].is_none())
        .unwrap_or(0);
    let turns = fit.to_camera.iter();
    let turns: Vec<_> = turns
        .map(|pose| pose.rotation.to_rotation_matrix())
        .collect();
    let up = upward(&turns, fit.screws[first].direction);
    let rotation = UnitQuaternion::rotation_between(&Vector3::z_axis(), &up)
        .unwrap_or_else(|| UnitQuaternion::from_scaled_axis(Vector3::x() * std::f64::consts::PI));
    Isometry3::from_parts(Translation3::from(anchor(fit, first).coords), rotation)
}

/// The place on a joint's axis nearest the points that the joint carries. A sliding joint
/// has no line, so it is the point nearest the joint before it, or an end of the first link.
fn anchor(fit: &Fit, motor: usize) -> Point3<f64> {
    let on_link = |want: usize| {
        fit.points
            .iter()
            .zip(&fit.structure.link_of_track)
            .filter(move |(_, link)| **link == Some(want))
            .filter_map(|(point, _)| *point)
    };
    let points: Vec<Point3<f64>> = on_link(motor).collect();
    if points.is_empty() {
        return fit.screws[motor].through;
    }
    let middle = points.iter().map(|p| p.coords).sum::<Vector3<f64>>() / points.len() as f64;
    if fit.screws[motor].slides() {
        let away = |point: &Point3<f64>| match fit.structure.parent[motor] {
            Some(carrier) => (point - anchor(fit, carrier)).norm(),
            None => -(point.coords - middle).norm(),
        };
        let nearest = points.iter().min_by(|a, b| away(a).total_cmp(&away(b)));
        return *nearest.expect("there are points");
    }
    fit.screws[motor].nearest_to(&middle.into()).through
}

/// Usual error of the axis direction (radians) and of its place.
fn screw_deviation(fit: &Fit, motor: usize) -> [f64; 2] {
    let start = fit.screw_start(motor);
    [0, 2].map(|offset| {
        fit.covariance.as_ref().map_or(f64::INFINITY, |covariance| {
            let variance =
                |index: usize| covariance[(start + offset + index, start + offset + index)];
            (variance(0) + variance(1)).max(0.0).sqrt()
        })
    })
}

/// Usual error of the focal length, as a fraction of it.
fn focal_deviation(fit: &Fit, camera: usize) -> f64 {
    let index = camera * CAMERA_SIZE;
    fit.covariance.as_ref().map_or(f64::INFINITY, |covariance| {
        covariance[(index, index)].max(0.0).sqrt()
    })
}
