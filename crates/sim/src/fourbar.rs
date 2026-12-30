//! Simulated four-bar linkages with random lengths and known answers, and the open
//! machines that look like them. One motor turns the crank.

use crate::{
    ArmDesign, ChannelDesign, Coupling, Facet, Follow, FourBar, Linkage, Mesh, Scene, Surface,
    solids::{Color, DARK, METAL, cylinder, dressed_block, placed},
};
use mechanism::{
    ActuationTerm, Actuator, Drive, Joint, JointId, JointKind, Learned, Link, LinkId, LoopClosure,
    Mechanism, MotorAddress,
};
use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use rand::{RngExt, SeedableRng, rngs::StdRng};
use std::f64::consts::FRAC_PI_2;

/// Thickness of a bar, and the step from one layer of bars to the next.
const LAYER: f64 = 0.006;
const HALF_WIDTH: f64 = 0.009;
const HEIGHT: f64 = 0.12;
/// Turns the plane of the linkage toward the cameras.
const YAW: f64 = 140.0;

const BODY: [Color; 4] = [
    [0.30, 0.33, 0.38],
    [0.86, 0.84, 0.78],
    [0.85, 0.52, 0.20],
    [0.24, 0.45, 0.60],
];

/// The lengths for a seed. The loop closes at every angle of the crank.
pub fn four_bar_lengths(seed: u64) -> FourBar {
    let mut rng = StdRng::seed_from_u64(seed);
    loop {
        let bar = FourBar {
            crank: rng.random_range(0.040..0.060),
            coupler: rng.random_range(0.090..0.170),
            rocker: rng.random_range(0.080..0.160),
            ground: rng.random_range(0.100..0.160),
            crank_at_zero: FRAC_PI_2,
        };
        if bar.closes(0.015) {
            return bar;
        }
    }
}

/// A closed loop: the far ends of the coupler and the rocker are pinned together.
pub fn four_bar(seed: u64) -> ArmDesign {
    build(seed, true)
}

/// The same drawing with no pin between the coupler and the rocker. Gears turn both
/// from the crank's motor, at the rates that the loop has at the start, so small
/// moves look the same.
pub fn open_four_bar(seed: u64) -> ArmDesign {
    build(seed, false)
}

/// A bar from the origin along x in the layer above `z`, with a pin boss at each end.
fn bar(length: f64, z: f64, color: Color, rng: &mut StdRng) -> Vec<Facet> {
    let [length, wide, low, high] = [length, HALF_WIDTH, z, z + LAYER].map(|v| v as f32);
    let mut facets = dressed_block([0.0, -wide, low], [length, wide, high], color, rng);
    for end in [0.0, length] {
        facets.extend(cylinder([end, 0.0, 0.0], 2, [low, high], wide, color));
        let cap = [high, high + 0.002];
        facets.extend(cylinder([end, 0.0, 0.0], 2, cap, 0.45 * wide, METAL));
    }
    facets
}

/// The plate and posts that carry the two ground pivots, in the frame of the plane.
fn stand(ground: f64, rng: &mut StdRng) -> Vec<Facet> {
    let [ground, layer, height] = [ground, LAYER, HEIGHT].map(|v| v as f32);
    let back = [-2.0 * layer, -layer];
    let mut facets = dressed_block(
        [-0.025, -0.020, back[0]],
        [ground + 0.025, 0.012, back[1]],
        BODY[0],
        rng,
    );
    for x in [0.0, ground] {
        let (low, high) = ([x - 0.01, -height, back[0]], [x + 0.01, -0.020, back[1]]);
        facets.extend(dressed_block(low, high, DARK, rng));
    }
    let foot = [ground + 0.025, -height + 0.008, 0.03];
    facets.extend(dressed_block([-0.025, -height, -0.05], foot, BODY[0], rng));
    facets.extend(cylinder([0.0; 3], 2, [back[1], 0.0], 0.004, METAL));
    let long = [back[1], 2.0 * layer];
    facets.extend(cylinder([ground, 0.0, 0.0], 2, long, 0.004, METAL));
    facets
}

/// Builds the four-bar machine for a seed: with a pin that closes the loop, or with
/// gears instead of the pin.
fn build(seed: u64, closed: bool) -> ArmDesign {
    let bars = four_bar_lengths(seed);
    let mut rng = StdRng::seed_from_u64(seed ^ 0xBA45);
    let travel = [rng.random_range(-2.8..-1.4), rng.random_range(1.4..2.8)];
    let [coupler_at_zero, rocker_at_zero] = bars.angles(bars.crank_at_zero);

    let plane = Isometry3::from_parts(
        Translation3::new(0.0, 0.0, HEIGHT),
        UnitQuaternion::from_axis_angle(&Vector3::z_axis(), YAW.to_radians())
            * UnitQuaternion::from_axis_angle(&Vector3::x_axis(), FRAC_PI_2),
    );
    let turned =
        |x: f64, z: f64, angle: f64| Isometry3::new(Vector3::new(x, 0.0, z), Vector3::z() * angle);

    let mut linkage = Linkage {
        stops: vec![travel],
        start: vec![0.0],
        follows: vec![
            Follow::Geared {
                motor: 0,
                ratio: 1.0,
                offset: 0.0,
            },
            Follow::Coupler {
                motor: 0,
                bar: bars,
            },
            Follow::Rocker {
                motor: 0,
                bar: bars,
            },
        ],
    };
    if !closed {
        const SMALL: f64 = 1e-6;
        let ahead = linkage.joints(&[SMALL]);
        let behind = linkage.joints(&[-SMALL]);
        for joint in 1..3 {
            linkage.follows[joint] = Follow::Geared {
                motor: 0,
                ratio: (ahead[joint] - behind[joint]) / (2.0 * SMALL),
                offset: 0.0,
            };
        }
    }

    let ranges = linkage.ranges();
    let joint = |index: usize, parent: usize, child: usize, origin, drive| Joint {
        name: format!("joint {}", index + 1),
        parent: LinkId(parent),
        child: LinkId(child),
        kind: Learned::verified(JointKind::Rotating, 0.0),
        origin: Learned::verified(origin, 0.0),
        axis: Learned::verified(Vector3::z(), 0.0),
        range: Learned::verified(ranges[index], 0.0),
        drive,
    };
    let follower = if closed {
        Drive::Passive
    } else {
        Drive::Active
    };
    let lengths = [bars.ground, bars.crank, bars.coupler, bars.rocker];
    let layers = [-2.0 * LAYER, 0.0, 0.0, 0.0];
    let links = (0..4).map(|index| Link {
        name: format!("part {index}"),
        points: vec![],
        body: None,
        weight: None,
        shape: vec![{
            let z = layers[index] + LAYER / 2.0;
            let ends = [0.0, lengths[index]].map(|x| Point3::new(x, 0.0, z));
            // The base is the world, so its capsule is given there.
            let [a, b] = if index == 0 {
                ends.map(|end| plane * end)
            } else {
                ends
            };
            (a, b, HALF_WIDTH)
        }],
    });
    let motor = MotorAddress("1".into());
    let mut mechanism = Mechanism {
        links: links.collect(),
        joints: vec![
            joint(
                0,
                0,
                1,
                plane * turned(0.0, 0.0, bars.crank_at_zero),
                Drive::Active,
            ),
            joint(
                1,
                1,
                2,
                turned(bars.crank, LAYER, coupler_at_zero - bars.crank_at_zero),
                follower,
            ),
            joint(
                2,
                0,
                3,
                plane * turned(bars.ground, 2.0 * LAYER, rocker_at_zero),
                follower,
            ),
        ],
        actuators: vec![Actuator {
            address: motor.clone(),
            reports_position: true,
            reports_load: true,
            torque_limit: Some(1.0),
            speed_limit: Some(3.0),
        }],
        millimeters_per_unit: Some(Learned::verified(1000.0, 0.0)),
        ..Default::default()
    };
    for (index, follow) in linkage.follows.iter().enumerate() {
        if let Follow::Geared { ratio, .. } = follow {
            mechanism.actuation.terms.push(ActuationTerm {
                motor: motor.clone(),
                joint: JointId(index),
                ratio: *ratio,
            });
            mechanism
                .actuation
                .joint_offsets
                .insert(JointId(index), 0.0);
        }
    }
    if closed {
        mechanism.loops = vec![LoopClosure {
            link_a: LinkId(2),
            pose_a: Isometry3::translation(bars.coupler, 0.0, LAYER),
            link_b: LinkId(3),
            pose_b: Isometry3::translation(bars.rocker, 0.0, 0.0),
            hinged: true,
        }];
    }
    debug_assert!(mechanism.validate().is_ok());

    let mesh = vec![
        placed(stand(bars.ground, &mut rng), &plane),
        bar(bars.crank, 0.0, BODY[2], &mut rng),
        bar(bars.coupler, 0.0, BODY[1], &mut rng),
        bar(bars.rocker, 0.0, BODY[3], &mut rng),
    ];
    ArmDesign {
        start: linkage.joints(&linkage.start),
        surface: Surface::Detailed,
        mechanism,
        masses: vec![0.0; 4],
        slack: 0.0,
        sticky: None,
        table: Some(0.0),
        clutter: vec![],
        mesh: Some(Mesh::new(mesh)),
        stickers: vec![],
        scene: Scene::Plain,
        rated_torque: 2.5,
        coupling: Coupling::Linked(linkage),
        channels: ChannelDesign::none(),
    }
}
