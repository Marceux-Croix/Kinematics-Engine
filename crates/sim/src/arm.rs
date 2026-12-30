//! The true design of a simulated arm. Only the simulator, tests and displays
//! may read it.

use crate::{Bar, ChannelDesign, Linkage, Mesh, Scene, Sticker};
use mechanism::{
    ActuationTerm, Actuator, Drive, Joint, JointId, JointKind, Learned, Link, LinkId, Mechanism,
    MotorAddress,
};
use nalgebra::{Isometry3, Point3, Vector3};
use std::f64::consts::{FRAC_PI_2, PI};

/// What there is to see on the links.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Surface {
    /// Screws, seams, labels and print lines.
    Detailed,
    /// Smooth plastic of one color.
    Bare,
    /// Smooth plastic with one printed sticker around the middle of each link.
    Stickered,
}

/// The full true description of one simulated machine: its joints, its weight, its look
/// and what is around it.
#[derive(Clone, Debug)]
pub struct ArmDesign {
    /// Joint positions at the start: a free pose, as a person would place the arm.
    pub start: Vec<f64>,
    pub surface: Surface,
    /// Joint ranges are the true mechanical stops.
    pub mechanism: Mechanism,
    /// Mass of each link in kilograms, at the middle of its shape.
    pub masses: Vec<f64>,
    /// Free play between each motor and its joint, in radians.
    pub slack: f64,
    /// A place where one joint is hard to turn: joint, position and the fraction of
    /// rated torque that gets it past.
    pub sticky: Option<(usize, f64, f64)>,
    /// Height of the table that the arm stands on. It holds the arm like a wall.
    pub table: Option<f64>,
    /// Still things around the arm, for the pictures only. They do not hold the arm.
    pub clutter: Vec<Bar>,
    /// The true look of the arm. Without it, each link is drawn as rounded bars.
    pub mesh: Option<Mesh>,
    /// Printed stickers on an arm that has its true look.
    pub stickers: Vec<Sticker>,
    /// What is around an arm that has its true look.
    pub scene: Scene,
    /// Torque that each motor can hold, in newton meters.
    pub rated_torque: f64,
    pub coupling: Coupling,
    /// The outputs and inputs besides the motors and cameras.
    pub channels: ChannelDesign,
}

/// How the motors move the joints.
#[derive(Clone, Debug)]
pub enum Coupling {
    /// Motor `i` turns joint `i`, as its term of the actuation map says.
    Serial,
    Linked(Linkage),
}

impl ArmDesign {
    /// Length of the stretched arm in meters: the sum of the steps between its joints.
    /// For a linked or branched machine, a length that lets a camera see all of it.
    pub fn reach(&self) -> f64 {
        if let Some([low, high]) = self.whole_bounds() {
            return 0.9 * (high - low).norm();
        }
        let joints = self.mechanism.joints.iter().skip(1);
        joints
            .map(|joint| joint.origin.value.translation.vector.norm())
            .sum()
    }

    /// Two opposite corners around all of a machine at its start, when it is not one
    /// chain of joints.
    pub(crate) fn whole_bounds(&self) -> Option<[Point3<f64>; 2]> {
        let joints = &self.mechanism.joints;
        let branched = joints.iter().enumerate().any(|(index, joint)| {
            joints[..index]
                .iter()
                .any(|other| other.parent == joint.parent)
        });
        let chain = matches!(self.coupling, Coupling::Serial) && !branched;
        let mesh = self.mesh.as_ref().filter(|_| !chain)?;
        let poses = mechanism::link_poses(&self.mechanism, &self.start).expect("valid design");
        let corners = mesh.0.iter().zip(poses).flat_map(|(facets, pose)| {
            let all = facets.iter().flat_map(|facet| facet.corners);
            all.map(move |corner| pose * corner.cast::<f64>())
        });
        let nowhere = [f64::INFINITY, -f64::INFINITY].map(|v| Point3::new(v, v, v));
        Some(corners.fold(nowhere, |[low, high], corner| {
            [low.inf(&corner), high.sup(&corner)]
        }))
    }
}

/// One link and the joint that carries it. The link runs along its own z axis.
pub(crate) struct Segment {
    pub axis: Vector3<f64>,
    pub origin: Isometry3<f64>,
    pub length: f64,
    pub radius: f64,
    pub range: [f64; 2],
    pub ratio: f64,
    pub offset: f64,
}

/// Builds a chain of rotating joints on a base, one motor for each joint. `base` is the
/// length and radius of the base, in meters.
pub(crate) fn chain(base: (f64, f64), segments: Vec<Segment>) -> ArmDesign {
    let link = |name: String, length: f64, radius: f64| Link {
        name,
        points: vec![],
        shape: vec![(Point3::origin(), Point3::new(0.0, 0.0, length), radius)],
        body: None,
        weight: None,
    };
    let mut mechanism = Mechanism {
        links: vec![link("base".into(), base.0, base.1)],
        millimeters_per_unit: Some(Learned::verified(1000.0, 0.0)),
        ..Default::default()
    };
    let mut masses = vec![0.5];
    for (index, segment) in segments.into_iter().enumerate() {
        let number = index + 1;
        let motor = MotorAddress(number.to_string());
        let joint = JointId(index);
        mechanism.links.push(link(
            format!("link {number}"),
            segment.length,
            segment.radius,
        ));
        mechanism.joints.push(Joint {
            name: format!("joint {number}"),
            parent: LinkId(index),
            child: LinkId(number),
            kind: Learned::verified(JointKind::Rotating, 0.0),
            origin: Learned::verified(segment.origin, 0.0),
            axis: Learned::verified(segment.axis, 0.0),
            range: Learned::verified(segment.range, 0.0),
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
            ratio: segment.ratio,
        });
        mechanism
            .actuation
            .joint_offsets
            .insert(joint, segment.offset);
        masses.push(600.0 * PI * segment.radius.powi(2) * segment.length);
    }
    debug_assert!(mechanism.validate().is_ok());
    let bent = |index| if index == 1 || index == 2 { 0.5 } else { 0.0 };
    ArmDesign {
        start: (0..mechanism.joints.len()).map(bent).collect(),
        surface: Surface::Detailed,
        mechanism,
        masses,
        slack: 0.0,
        sticky: None,
        table: Some(0.0),
        clutter: vec![],
        mesh: None,
        stickers: vec![],
        scene: Scene::Plain,
        rated_torque: 2.5,
        coupling: Coupling::Serial,
        channels: ChannelDesign::none(),
    }
}

/// The desktop arm with a jaw in place of its last joint. The jaw turns away from a
/// fixed one, which belongs to the link before it.
pub fn arm_with_gripper() -> ArmDesign {
    let mut design = desktop_arm();
    let arm = &mut design.mechanism;
    let wrist = &mut arm.links[5];
    wrist.shape.push((
        Point3::new(0.0, 0.014, 0.05),
        Point3::new(0.0, 0.014, 0.10),
        0.005,
    ));
    arm.links[6].shape = vec![(Point3::origin(), Point3::new(0.0, 0.0, 0.05), 0.005)];
    let jaw = &mut arm.joints[5];
    jaw.name = "jaw".into();
    jaw.origin.value = Isometry3::translation(0.0, -0.014, 0.05);
    jaw.axis.value = Vector3::x();
    // Upright beside the fixed jaw it is closed.
    jaw.range.value = [-0.15, 1.2];
    design.masses[6] = 0.02;
    design
}

/// A six-joint desktop arm with a reach of about 400 mm.
pub fn desktop_arm() -> ArmDesign {
    let up = |z| Isometry3::translation(0.0, 0.0, z);
    let segment = |axis, z, length, radius, range, ratio, offset| Segment {
        axis,
        origin: up(z),
        length,
        radius,
        range,
        ratio,
        offset,
    };
    let (y, z) = (Vector3::y(), Vector3::z());
    let arm = chain(
        (0.05, 0.045),
        vec![
            segment(z, 0.05, 0.05, 0.030, [-2.6, 2.6], 1.0, 0.0),
            segment(y, 0.05, 0.14, 0.020, [-1.7, 1.7], -1.0, 0.2),
            segment(y, 0.14, 0.12, 0.017, [-2.3, 2.3], 1.0, -0.3),
            segment(z, 0.12, 0.04, 0.016, [-2.8, 2.8], 1.0, 0.0),
            segment(y, 0.04, 0.05, 0.014, [-FRAC_PI_2, FRAC_PI_2], -1.0, 0.1),
            segment(z, 0.05, 0.04, 0.012, [-2.8, 2.8], 1.0, 0.0),
        ],
    );
    ArmDesign {
        channels: ChannelDesign::bench(),
        ..arm
    }
}
