//! The LEAP Hand, an open robot hand with four fingers and sixteen motors by Carnegie
//! Mellon University, with its palm fixed and its fingers up. See
//! `assets/leap_hand/README.md` for the source and the license.

use crate::{
    ArmDesign, ChannelDesign, Coupling, Mesh, Scene, Surface,
    solids::{DARK, block, placed},
};
use mechanism::{
    ActuationTerm, Actuator, Drive, Joint, JointId, JointKind, Learned, Link, LinkId, Mechanism,
    MotorAddress,
};
use nalgebra::{
    Isometry3, Matrix3, Point3, Quaternion, Rotation3, Translation3, UnitQuaternion, Vector3,
};
use std::sync::Arc;

/// Height of the palm's origin over the table, in meters.
const HEIGHT: f64 = 0.15;
/// Direction that the palm faces, in degrees about the upright axis.
const FACING: f64 = 50.0;

const COLORS: [[f32; 3]; 2] = [[0.2, 0.2, 0.2], [1.0, 1.0, 1.0]];

/// Two ends and a radius of a rounded bar, in the frame of its link.
type Bar = ([f64; 3], [f64; 3], f64);

/// One body of the model after the palm, with its joint.
struct Body {
    /// Index of the parent link. The palm is link 0.
    parent: usize,
    place: [f64; 3],
    /// Turn as a quaternion, real part first.
    turn: [f64; 4],
    range: [f64; 2],
    start: f64,
    mass: f64,
    shape: Bar,
}

const SIDE: [f64; 4] = [0.500003, 0.5, 0.5, -0.499997];
const KNUCKLE: [f64; 4] = [0.500003, -0.5, -0.499997, 0.5];
const MIDDLE: [f64; 4] = [0.500003, 0.5, -0.5, 0.499997];
const STRAIGHT: [f64; 4] = [1.0, 0.0, 0.0, 0.0];

/// A finger without the thumb: its place on the palm, then the three parts after it.
fn finger(first: usize, place: [f64; 3]) -> [Body; 4] {
    let body = |parent, place, turn, range, start, mass, shape| Body {
        parent,
        place,
        turn,
        range,
        start,
        mass,
        shape,
    };
    let bs = ([0.0, 0.0, 0.0145], [-0.0122, 0.0381, 0.0145], 0.013);
    let px = ([0.0, 0.0, -0.011], [0.015, 0.0, -0.011], 0.012);
    let md = ([0.0, 0.0, 0.015], [0.0, -0.036, 0.015], 0.012);
    let ds = ([0.0, 0.0, 0.0145], [0.0, -0.038, 0.0145], 0.011);
    [
        body(0, place, SIDE, [-0.314, 2.23], 0.5, 0.044, bs),
        body(
            first,
            [-0.0122, 0.0381, 0.0145],
            KNUCKLE,
            [-1.047, 1.047],
            0.0,
            0.032,
            px,
        ),
        body(
            first + 1,
            [0.015, 0.0143, -0.013],
            MIDDLE,
            [-0.506, 1.885],
            0.5,
            0.037,
            md,
        ),
        body(
            first + 2,
            [0.0, -0.0361, 0.0002],
            STRAIGHT,
            [-0.366, 2.042],
            0.4,
            0.016,
            ds,
        ),
    ]
}

/// The four bodies of the thumb, from the palm to the tip. `first` is the link number
/// of the first one.
fn thumb(first: usize) -> [Body; 4] {
    [
        Body {
            parent: 0,
            place: [-0.0693, -0.0012, -0.0216],
            turn: [0.707109, 0.0, 0.707105, 0.0],
            range: [-0.349, 2.094],
            start: 0.7,
            mass: 0.032,
            shape: ([0.0, 0.0, -0.011], [0.0, 0.0143, -0.011], 0.012),
        },
        Body {
            parent: first,
            place: [0.0, 0.0143, -0.013],
            turn: MIDDLE,
            range: [-0.349, 2.094],
            start: 0.4,
            mass: 0.003,
            shape: ([0.0, 0.0, -0.004], [0.0, 0.0145, -0.017], 0.009),
        },
        Body {
            parent: first + 1,
            place: [0.0, 0.0145, -0.017],
            turn: [0.707109, -0.707105, 0.0, 0.0],
            range: [-0.47, 2.443],
            start: 0.4,
            mass: 0.038,
            shape: ([0.0, 0.0, -0.014], [0.0, 0.0466, -0.014], 0.012),
        },
        Body {
            parent: first + 2,
            place: [0.0, 0.0466, 0.0002],
            turn: [1.32679e-6, 0.0, 0.0, 1.0],
            range: [-1.34, 1.88],
            start: 0.3,
            mass: 0.049,
            shape: ([0.0, 0.0, -0.0145], [0.0, -0.045, -0.0145], 0.011),
        },
    ]
}

/// Where the palm stands: fingers (the palm's x) up, its face (the palm's -z) toward
/// the cameras.
fn palm() -> Isometry3<f64> {
    let (sine, cosine) = FACING.to_radians().sin_cos();
    let up = Vector3::z();
    let back = Vector3::new(-cosine, -sine, 0.0);
    let side = back.cross(&up);
    let turn = Rotation3::from_matrix_unchecked(Matrix3::from_columns(&[up, side, back]));
    Isometry3::from_parts(
        Translation3::new(0.0, 0.0, HEIGHT),
        UnitQuaternion::from_rotation_matrix(&turn),
    )
}

/// The right hand, its motors numbered finger by finger with the thumb last.
pub fn leap_hand() -> ArmDesign {
    let bodies: Vec<Body> = [
        finger(1, [-0.007, 0.023, -0.0187]),
        finger(5, [-0.0071, -0.0224, -0.0187]),
        finger(9, [-0.00709, -0.0678, -0.0187]),
        thumb(13),
    ]
    .into_iter()
    .flatten()
    .collect();
    let palm = palm();
    let point = |at: [f64; 3]| Point3::from(at);
    let capsule = |(a, b, radius): Bar| (point(a), point(b), radius);

    // The base is the world: the palm and the post that holds it.
    let mut base: Vec<_> = [0.008, -0.037, -0.082]
        .map(|y| {
            let (a, b) = (point([-0.085, y, -0.014]), point([-0.04, y, -0.014]));
            (palm * a, palm * b, 0.015)
        })
        .into();
    let foot = palm * point([-0.06, -0.035, -0.014]);
    base.push((Point3::new(foot.x, foot.y, 0.012), foot, 0.012));
    let mut mechanism = Mechanism {
        links: vec![Link {
            name: "base".into(),
            points: vec![],
            shape: base,
            body: None,
            weight: None,
        }],
        millimeters_per_unit: Some(Learned::verified(1000.0, 0.0)),
        ..Default::default()
    };
    for (index, body) in bodies.iter().enumerate() {
        let [w, x, y, z] = body.turn;
        let origin = Isometry3::from_parts(
            Translation3::from(body.place),
            UnitQuaternion::from_quaternion(Quaternion::new(w, x, y, z)),
        );
        let origin = if body.parent == 0 {
            palm * origin
        } else {
            origin
        };
        let joint = JointId(index);
        let motor = MotorAddress((index + 1).to_string());
        mechanism.links.push(Link {
            name: format!("link {}", index + 1),
            points: vec![],
            shape: vec![capsule(body.shape)],
            body: None,
            weight: None,
        });
        mechanism.joints.push(Joint {
            name: format!("joint {}", index + 1),
            parent: LinkId(body.parent),
            child: LinkId(index + 1),
            kind: Learned::verified(JointKind::Rotating, 0.0),
            origin: Learned::verified(origin, 0.0),
            axis: Learned::verified(-Vector3::z(), 0.0),
            range: Learned::verified(body.range, 0.0),
            drive: Drive::Active,
        });
        mechanism.actuators.push(Actuator {
            address: motor.clone(),
            reports_position: true,
            reports_load: true,
            torque_limit: Some(1.0),
            speed_limit: Some(3.0),
        });
        mechanism.actuation.terms.push(ActuationTerm {
            motor,
            joint,
            ratio: 1.0,
        });
        mechanism.actuation.joint_offsets.insert(joint, 0.0);
    }
    debug_assert!(mechanism.validate().is_ok());

    let mut mesh = Mesh::read(include_bytes!("../assets/leap_hand/links.bin"), &COLORS)
        .0
        .as_ref()
        .clone();
    mesh[0] = placed(std::mem::take(&mut mesh[0]), &palm);
    let [x, y] = [foot.x as f32, foot.y as f32];
    let top = foot.z as f32;
    mesh[0].extend(block(
        [x - 0.012, y - 0.012, 0.012],
        [x + 0.012, y + 0.012, top],
        DARK,
    ));
    mesh[0].extend(block(
        [x - 0.06, y - 0.06, 0.0],
        [x + 0.06, y + 0.06, 0.012],
        DARK,
    ));

    ArmDesign {
        start: bodies.iter().map(|body| body.start).collect(),
        surface: Surface::Detailed,
        masses: std::iter::once(0.237)
            .chain(bodies.iter().map(|body| body.mass))
            .collect(),
        mechanism,
        slack: 0.0,
        sticky: None,
        table: Some(0.0),
        clutter: vec![],
        mesh: Some(Mesh(Arc::new(mesh))),
        stickers: vec![],
        scene: Scene::Plain,
        rated_torque: 0.9,
        coupling: Coupling::Serial,
        channels: ChannelDesign::none(),
    }
}
