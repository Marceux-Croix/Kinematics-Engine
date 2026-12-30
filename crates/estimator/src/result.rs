//! Turns a finished fit into a mechanism, the machine model that the rest of the program uses.
//!
//! What goes in: the `Fit`, in the frame of the first camera and named by the numbers of the
//! joints. What comes out: a `Mechanism` with links, joints, motors, closed rings and cameras
//! in a frame that stands upright on the base of the machine. Axes, places and focal lengths come
//! with their uncertainty. The kind of a joint is a choice, so it has none. A value that must not
//! be trusted is marked as unknown, with the reason.

use crate::{
    Fit, Observations, Pin,
    model::{CAMERA_SIZE, ONLY_SLIDES},
    place_errors::place_errors,
    residuals::Motions,
    upright::upward,
    wild_points::near_points,
};
use mechanism::{
    ActuationTerm, Actuator, CameraModel, Drive, Joint, JointId, JointKind, Learned, Link, LinkId,
    LoopClosure, Mechanism, MotorAddress,
};
use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};

/// A camera that sees fewer points of the machine than this has no known place.
const FEWEST_POINTS: usize = 8;

/// Returns the machine model. The root frame has its origin on the axis of the first joint, and
/// z points up. Joint positions count from the reference pose, and each range covers only
/// positions that the machine has already visited. Lengths have no unit until the user gives
/// one known length. `motors` holds the address of each motor. A motor that moves nothing that
/// a camera sees has no joint, and a note says so.
pub fn to_mechanism(fit: &Fit, seen: &Observations, motors: &[MotorAddress]) -> Mechanism {
    let seen = &fit.structure.as_joints(seen);
    let root = root_frame(fit);
    let to_root = root.inverse();
    let anchors: Vec<Point3<f64>> = (0..fit.screws.len()).map(|m| anchor(fit, m)).collect();
    let places = places(fit);
    let errors = place_errors(fit, seen, &places);

    let frame_of =
        |motor: usize| Isometry3::from_parts(anchors[motor].coords.into(), root.rotation);
    let mut mechanism = Mechanism {
        links: vec![Link {
            name: "base".into(),
            points: vec![],
            shape: vec![],
            body: None,
            weight: None,
        }],
        ..Default::default()
    };
    for joint in 0..fit.screws.len() {
        let parent = fit.structure.parent[joint];
        let parent_frame = parent.map_or(root, frame_of);
        let points: Vec<_> = places.points[joint]
            .iter()
            .zip(&errors.points[joint])
            .map(|((_, point), error)| with_error(*point, *error))
            .collect();
        let [tilt, shift] = screw_deviation(fit, joint);
        let origin = parent_frame.inv_mul(&frame_of(joint));
        let axis = to_root * fit.screws[joint].direction.into_inner();
        let axis = match fit.doubt(joint) {
            Some(reason) => Learned::unknown(axis, reason),
            None => Learned::estimated(axis, tilt.max(fit.direction_apart(joint))),
        };
        let next = (0..fit.screws.len()).filter(|&m| fit.structure.parent[m] == Some(joint));
        let ends: Vec<Point3<f64>> = next
            .map(|m| frame_of(joint).inverse_transform_point(&anchors[m]))
            .collect();
        mechanism.links.push(Link {
            name: format!("link {}", joint + 1),
            shape: rough_shape(&points, ends),
            points,
            body: None,
            weight: None,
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
            let pose = places.cameras[camera];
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
                    with_error(pose, errors.cameras[camera])
                } else {
                    Learned::unknown(pose, reason)
                },
            }
        })
        .collect();
    mechanism
}

/// The places that the model stores, calculated from a fit.
pub(crate) struct Places {
    /// For each joint, the points of its link in the frame of that link, with the numbers of
    /// their tracks.
    pub points: Vec<Vec<(usize, Point3<f64>)>>,
    /// The pose of each camera in the frame of the base.
    pub cameras: Vec<Isometry3<f64>>,
}

/// Returns the places of all points and cameras.
pub(crate) fn places(fit: &Fit) -> Places {
    let root = root_frame(fit);
    let on_link = |joint: usize| {
        let frame = Isometry3::from_parts(anchor(fit, joint).coords.into(), root.rotation);
        let own = points_on(fit, joint).into_iter();
        own.map(|(track, point)| (track, frame.inverse_transform_point(&point)))
            .collect()
    };
    let to_root = root.inverse();
    let cameras = fit.to_camera.iter();
    Places {
        points: (0..fit.screws.len()).map(on_link).collect(),
        cameras: cameras.map(|pose| to_root * pose.inverse()).collect(),
    }
}

/// Returns an estimated value with its error, when that is known.
fn with_error<T>(value: T, error: Option<f64>) -> Learned<T> {
    match error {
        Some(error) => Learned::estimated(value, error),
        None => Learned::without_deviation(value),
    }
}

/// Returns the kind of a joint (turn or slide), which is as doubtful as its axis. There is one
/// exception: on a machine that only slides, the kinds are known and the directions are not.
fn kind(fit: &Fit, joint: usize) -> Learned<JointKind> {
    let kind = fit.screws[joint].kind;
    match fit.doubt(joint) {
        Some(reason) if reason != ONLY_SLIDES => Learned::unknown(kind, reason),
        _ => Learned::without_deviation(kind),
    }
}

/// Returns a pin of a closed ring as its place in the frames of its two links, with z along its
/// axis. `frame_of` gives the frame of a link, and `root` that of the base.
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

/// Returns the lowest and the highest position of a joint in the pictures, counted from the
/// reference pose.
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

/// Returns a rough shape of a link: capsules (rods with round ends) from its joint to each next
/// joint, or in the direction of its points when no joint follows. Each capsule has its two
/// ends and its radius, which is the usual distance of the points from the line of the rod.
/// Empty for a link without points.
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

/// Returns the frame of the base: the origin on the axis of the first joint, and z up.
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

/// Returns the origin of a joint: the place on its axis nearest the points on its link. A
/// sliding joint has no line, so its origin is a point on its link: the one nearest the joint
/// before it, or for a joint on the base the one farthest from the middle, which is an end of
/// the link.
pub(crate) fn anchor(fit: &Fit, motor: usize) -> Point3<f64> {
    let points: Vec<_> = points_on(fit, motor)
        .into_iter()
        .map(|(_, point)| point)
        .collect();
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

/// Returns the places of the points on the link of a joint with the numbers of their tracks,
/// without those far away from the others.
fn points_on(fit: &Fit, joint: usize) -> Vec<(usize, Point3<f64>)> {
    let own = (0..fit.points.len()).filter(|&t| fit.structure.link_of_track[t] == Some(joint));
    near_points(
        own.filter_map(|track| Some((track, fit.points[track]?)))
            .collect(),
    )
}

/// Returns the usual error of the axis direction (radians) and of the place of the axis (units
/// of length).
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

/// Returns the usual error of the focal length, as a share of it.
fn focal_deviation(fit: &Fit, camera: usize) -> f64 {
    let index = camera * CAMERA_SIZE;
    fit.covariance.as_ref().map_or(f64::INFINITY, |covariance| {
        covariance[(index, index)].max(0.0).sqrt()
    })
}
