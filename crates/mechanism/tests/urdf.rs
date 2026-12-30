//! The robot file, read back and compared with the mechanism.

use mechanism::*;
use nalgebra::{Isometry3, Point3, Rotation3, Translation3, Unit, UnitQuaternion, Vector3};

fn arm() -> Mechanism {
    let link = |name: &str| Link {
        name: name.into(),
        points: vec![],
        shape: vec![(Point3::origin(), Point3::new(0.0, 0.3, 0.4), 0.05)],
        body: None,
        weight: None,
    };
    let joint = |index: usize, origin: Isometry3<f64>, axis: Vector3<f64>| Joint {
        name: format!("joint {}", index + 1),
        parent: LinkId(index),
        child: LinkId(index + 1),
        kind: Learned::estimated(JointKind::Rotating, 0.0),
        origin: Learned::estimated(origin, 0.0),
        axis: Learned::estimated(axis.normalize(), 0.0),
        range: Learned::estimated([-1.0, 1.5], 0.0),
        drive: Drive::Active,
    };
    let turned = Isometry3::new(Vector3::new(0.1, 0.2, 0.9), Vector3::new(0.4, -1.1, 2.0));
    Mechanism {
        links: ["base <1>", "a", "b"].map(link).into(),
        joints: vec![
            joint(0, Isometry3::translation(0.0, 0.0, 0.5), Vector3::z()),
            joint(1, turned, Vector3::new(0.3, 1.0, 0.1)),
        ],
        millimeters_per_unit: Some(Learned::estimated(200.0, 1.0)),
        ..Default::default()
    }
}

/// The numbers of an attribute, for each time it appears in the text.
fn numbers(text: &str, attribute: &str) -> Vec<Vec<f64>> {
    let start = format!("{attribute}=\"");
    text.split(&start)
        .skip(1)
        .map(|rest| rest.split('"').next().unwrap())
        .map(|value| value.split(' ').map(|n| n.parse().unwrap()).collect())
        .collect()
}

#[test]
fn the_file_describes_the_same_arm_in_meters() {
    let arm = arm();
    let text = to_urdf(&arm, "arm").unwrap().text;
    let joints = text.split("<joint ").skip(1);
    let mut pose = Isometry3::identity();
    let positions = [0.7, -0.4];
    for (joint, position) in joints.zip(positions) {
        let [xyz, axis] = &numbers(joint, "xyz")[..] else {
            panic!("a joint has one origin and one axis");
        };
        let rpy = &numbers(joint, "rpy")[0];
        // Fixed-axis roll, pitch and yaw, as the URDF standard says.
        let turn = Rotation3::from_axis_angle(&Vector3::z_axis(), rpy[2])
            * Rotation3::from_axis_angle(&Vector3::y_axis(), rpy[1])
            * Rotation3::from_axis_angle(&Vector3::x_axis(), rpy[0]);
        let origin = Isometry3::from_parts(
            Translation3::new(xyz[0], xyz[1], xyz[2]),
            UnitQuaternion::from_rotation_matrix(&turn),
        );
        let axis = Unit::new_normalize(Vector3::new(axis[0], axis[1], axis[2]));
        pose = pose * origin * UnitQuaternion::from_axis_angle(&axis, position);
    }
    let tip = pose * Point3::new(0.0, 0.06, 0.08);
    let truth = link_poses(&arm, &positions).unwrap()[2] * Point3::new(0.0, 0.3, 0.4);
    assert!((tip.coords - truth.coords * 0.2).norm() < 1e-5);
    assert_eq!(numbers(&text, "lower"), [[-1.0], [-1.0]]);
    assert!(text.contains("base &lt;1&gt;") && !text.contains("<1>"));
}

#[test]
fn an_arm_without_a_size_is_refused() {
    let mut arm = arm();
    arm.millimeters_per_unit = None;
    assert_eq!(to_urdf(&arm, "arm"), Err(UrdfError::NoScale));
}

/// One motor turn of one radian slides the joint by half a unit, which is 0.1 meters.
#[test]
fn a_sliding_joint_has_its_range_speed_and_force_in_meters() {
    let mut arm = arm();
    arm.joints[1].kind = Learned::estimated(JointKind::Sliding, 0.0);
    let motor = MotorAddress("7".into());
    arm.actuators.push(Actuator {
        address: motor.clone(),
        reports_position: true,
        reports_load: false,
        torque_limit: Some(2.0),
        speed_limit: Some(3.0),
    });
    arm.actuation.terms.push(ActuationTerm {
        motor,
        joint: JointId(1),
        ratio: -0.5,
    });
    let text = to_urdf(&arm, "arm").unwrap().text;
    let joint = text.split("<joint ").nth(2).unwrap();
    assert!(joint.contains("type=\"prismatic\""));
    let value = |name| numbers(joint, name)[0][0];
    let close = |name, wanted: f64| assert!((value(name) - wanted).abs() < 1e-6, "{name}");
    close("lower", -0.2);
    close("upper", 0.3);
    close("velocity", 0.3);
    close("effort", 20.0);
}

#[test]
fn a_solid_shape_goes_into_a_mesh_file_and_its_capsules_are_for_contact() {
    let mut arm = arm();
    let body = Body {
        corners: vec![
            [0.0; 3].into(),
            [1.0, 0.0, 0.0].into(),
            [0.0, 2.0, 0.0].into(),
        ],
        triangles: vec![[0, 1, 2], [0, 2, 1]],
        seen: vec![true; 2],
        capsules: vec![(Point3::origin(), Point3::new(1.0, 0.0, 0.0), 0.5)],
    };
    arm.links[1].body = Some(body);
    let files = to_urdf(&arm, "../my \"arm\"").unwrap();
    let [mesh] = &files.meshes[..] else {
        panic!("one part has a shape");
    };
    assert_eq!(mesh.name, "___my__arm__link_1.stl");
    // The first corner number after the header, the count, the normal and the first corner.
    let x = f32::from_le_bytes(mesh.bytes[108..112].try_into().unwrap());
    assert_eq!(x, 0.2);
    let part = files.text.split("<link ").nth(2).unwrap();
    assert_eq!(part.matches("<visual>").count(), 1);
    assert!(part.contains(&format!("<mesh filename=\"{}\"/>", mesh.name)));
    assert_eq!(part.matches("<collision>").count(), 3);
    assert_eq!(numbers(part, "radius"), [[0.1]; 3]);
    let other = files.text.split("<link ").nth(3).unwrap();
    assert_eq!(other.matches("<visual>").count(), 3);
}

#[test]
fn a_bar_without_a_length_is_one_ball() {
    let mut arm = arm();
    let place = Point3::new(0.0, 0.0, 0.1);
    arm.links[2].shape = vec![(place, place, 0.05)];
    let text = to_urdf(&arm, "arm").unwrap().text;
    let part = text.split("<link ").nth(3).unwrap();
    assert!(!part.contains("<cylinder"));
    assert_eq!(part.matches("<sphere").count(), 2);
}
