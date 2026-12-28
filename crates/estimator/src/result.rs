//! Turns a finished fit into a mechanism with uncertainties.

use crate::{Fit, model::CAMERA_SIZE};
use mechanism::{
    ActuationTerm, Actuator, CameraModel, Drive, Joint, JointId, JointKind, Learned, Link, LinkId,
    Mechanism, MotorAddress,
};
use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};

/// The root frame has its origin on the first joint's axis and z along it. Joint
/// positions equal motor movement since the reference pose. Lengths have no unit
/// until the user gives one known length.
pub fn to_mechanism(fit: &Fit, motors: &[MotorAddress]) -> Mechanism {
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
    for (motor, address) in motors.iter().enumerate() {
        let parent = fit.structure.parent[motor];
        let parent_frame = parent.map_or(root, frame_of);
        let points = fit.points.iter().zip(&fit.structure.link_of_track);
        let points = points
            .filter(|(_, link)| **link == Some(motor))
            .filter_map(|(point, _)| *point)
            .map(|point| Learned::estimated(frame_of(motor).inverse_transform_point(&point), 0.0));
        let [tilt, shift] = screw_deviation(fit, motor);
        let origin = parent_frame.inv_mul(&frame_of(motor));
        mechanism.links.push(Link {
            name: format!("link {}", motor + 1),
            points: points.collect(),
            shape: vec![],
        });
        mechanism.joints.push(Joint {
            name: format!("joint {}", motor + 1),
            parent: LinkId(parent.map_or(0, |parent| parent + 1)),
            child: LinkId(motor + 1),
            kind: Learned::estimated(JointKind::Rotating, 0.0),
            origin: Learned::estimated(origin, shift),
            axis: if fit.rivals[motor].is_some() {
                let axis = to_root * fit.screws[motor].direction.into_inner();
                Learned::unknown(axis, "two answers fit the pictures equally well; another camera angle would settle it")
            } else if fit.solved[motor] {
                Learned::estimated(to_root * fit.screws[motor].direction.into_inner(), tilt)
            } else {
                Learned::unknown(Vector3::z(), "the camera cannot see this part well enough")
            },
            range: Learned::unknown([0.0, 0.0], "the limits are not measured yet"),
            drive: Drive::Active,
        });
        mechanism.actuators.push(Actuator {
            address: address.clone(),
            reports_position: true,
            reports_load: false,
            torque_limit: None,
            speed_limit: None,
        });
        mechanism.actuation.terms.push(ActuationTerm {
            motor: address.clone(),
            joint: JointId(motor),
            ratio: 1.0,
        });
    }
    mechanism.cameras = (0..fit.lenses.len())
        .map(|camera| CameraModel {
            name: format!("camera {}", camera + 1),
            lens: Learned::estimated(fit.lenses[camera], focal_deviation(fit, camera)),
            pose: Learned::estimated(to_root * fit.to_camera[camera].inverse(), 0.0),
        })
        .collect();
    mechanism
}

fn root_frame(fit: &Fit) -> Isometry3<f64> {
    let first = (0..fit.screws.len())
        .find(|&motor| fit.structure.parent[motor].is_none())
        .unwrap_or(0);
    let up = fit.screws[first].direction.into_inner();
    let rotation = UnitQuaternion::rotation_between(&Vector3::z(), &up)
        .unwrap_or_else(|| UnitQuaternion::from_scaled_axis(Vector3::x() * std::f64::consts::PI));
    Isometry3::from_parts(Translation3::from(anchor(fit, first).coords), rotation)
}

/// The place on a joint's axis nearest the points that the joint carries.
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
