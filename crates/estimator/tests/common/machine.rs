//! Builds test machines from parts, with joints of any kind and motors of any use.

use super::{Case, film, webcams};
use mechanism::*;
use nalgebra::{Isometry3, Point3, Vector3};
use rand::{RngExt, SeedableRng, rngs::StdRng};
use sim::{ArmDesign, desktop_arm};

pub struct Part {
    /// The part that carries this one. 0 is the base.
    pub on: usize,
    pub kind: JointKind,
    pub at: [f64; 3],
    pub axis: [f64; 3],
    pub length: f64,
}

pub fn part(on: usize, kind: JointKind, at: [f64; 3], axis: [f64; 3], length: f64) -> Part {
    Part {
        on,
        kind,
        at,
        axis,
        length,
    }
}

/// `terms` holds a motor, a joint and the joint movement for each unit of motor movement.
pub fn machine(parts: &[Part], terms: &[(usize, usize, f64)]) -> ArmDesign {
    let link = |name: String, length: f64| Link {
        name,
        points: vec![],
        shape: vec![(Point3::origin(), Point3::new(0.0, 0.0, length), 0.025)],
        body: None,
        weight: None,
    };
    let mut mechanism = Mechanism {
        links: vec![link("base".into(), 0.02)],
        millimeters_per_unit: Some(Learned::verified(1000.0, 0.0)),
        ..Default::default()
    };
    for (index, part) in parts.iter().enumerate() {
        let [x, y, z] = part.at;
        mechanism
            .links
            .push(link(format!("link {index}"), part.length));
        mechanism.joints.push(Joint {
            name: format!("joint {index}"),
            parent: LinkId(part.on),
            child: LinkId(index + 1),
            kind: Learned::verified(part.kind, 0.0),
            origin: Learned::verified(Isometry3::translation(x, y, z), 0.0),
            axis: Learned::verified(Vector3::from(part.axis).normalize(), 0.0),
            range: Learned::verified([-2.0, 2.0], 0.0),
            drive: Drive::Active,
        });
    }
    let motors = terms.iter().map(|(motor, _, _)| motor + 1).max();
    for motor in 0..motors.unwrap_or(0) {
        mechanism.actuators.push(Actuator {
            address: MotorAddress(motor.to_string()),
            reports_position: true,
            reports_load: false,
            torque_limit: None,
            speed_limit: None,
        });
    }
    let term = |&(motor, joint, ratio): &(usize, usize, f64)| ActuationTerm {
        motor: MotorAddress(motor.to_string()),
        joint: JointId(joint),
        ratio,
    };
    mechanism.actuation.terms = terms.iter().map(term).collect();
    ArmDesign {
        start: vec![0.0; parts.len()],
        masses: vec![0.1; parts.len() + 1],
        mechanism,
        ..desktop_arm()
    }
}

/// Joint positions of a machine. A joint without a motor stays at zero.
pub fn joints_at(design: &ArmDesign, motors: &[f64]) -> Vec<f64> {
    let map = &design.mechanism.actuation;
    let read = |address: &MotorAddress| motors.get(address.0.parse::<usize>().ok()?).copied();
    (0..design.mechanism.joints.len())
        .map(|joint| map.joint_position(JointId(joint), read).unwrap_or(0.0))
        .collect()
}

/// Films a machine while its motors stand at `motors`, pose by pose, counted from zero.
/// The motors report other numbers, because each one has its own zero.
pub fn watch_machine(
    design: ArmDesign,
    seed: u64,
    cameras: usize,
    noise: f64,
    motors: Vec<Vec<f64>>,
) -> Case {
    let mut rng = StdRng::seed_from_u64(seed ^ 0x51DE);
    let cameras = webcams(&mut rng, cameras);
    let poses = motors.iter().map(|pose| joints_at(&design, pose)).collect();
    let zeros: Vec<f64> = motors[0]
        .iter()
        .map(|_| rng.random_range(-1.0..1.0))
        .collect();
    let report = |pose: &Vec<f64>| pose.iter().zip(&zeros).map(|(q, zero)| q + zero).collect();
    let reported = motors.iter().map(report).collect();
    film(design, seed, cameras, noise, &mut rng, poses, reported)
}

/// The start, `reach` of each motor alone in six poses, and then `mixed` poses in which
/// all motors move.
pub fn motor_moves(seed: u64, motors: usize, reach: f64, mixed: usize) -> Vec<Vec<f64>> {
    let mut rng = StdRng::seed_from_u64(seed);
    let mut poses = vec![vec![0.0; motors]];
    for motor in 0..motors {
        for share in [-1.0, -0.66, -0.33, 0.33, 0.66, 1.0] {
            let mut pose = vec![0.0; motors];
            pose[motor] = share * reach;
            poses.push(pose);
        }
    }
    let mut pose = || {
        (0..motors)
            .map(|_| rng.random_range(-reach..reach))
            .collect()
    };
    poses.extend((0..mixed).map(|_| pose()));
    poses
}
