//! A simulated small machine with sliding parts: two jaws that one motor drives toward each
//! other, a roller, a motor that moves nothing that a camera can see, a pump, a
//! heater and two sensors. The program is told none of this.

use crate::{
    ArmDesign, ChannelDesign, Coupling, Facet, Follow, Linkage, Mesh, Scene, SensorDesign, Surface,
    solids::{Color, DARK, METAL, PAPER, cylinder, dressed_block, placed},
};
use device::{InputInfo, OutputInfo};
use mechanism::{
    ActuationTerm, Actuator, Drive, Joint, JointId, JointKind, Learned, Link, LinkId, Mechanism,
    MotorAddress,
};
use nalgebra::{Isometry3, Point3, Vector3};
use rand::{SeedableRng, rngs::StdRng};

/// Turns the long side of the machine toward the cameras.
const YAW: f64 = -40.0;
/// Meters that a jaw slides for one radian of its motor.
const PITCH: f64 = 0.01;
const JAW_AT: f64 = 0.045;
const JAW_HEIGHT: f64 = 0.11;
const ROLLER_HEIGHT: f64 = 0.055;
const ROLLER_RADIUS: f32 = 0.028;

const FRAME: Color = [0.28, 0.32, 0.36];
const JAW: Color = [0.80, 0.55, 0.22];
const BLUE: Color = [0.55, 0.70, 0.78];

/// The shape of the fixed frame: base plate, rails, posts, bearings and motor housings.
fn frame(rng: &mut StdRng) -> Vec<Facet> {
    let mut facets = dressed_block([-0.15, -0.08, 0.0], [0.15, 0.08, 0.012], FRAME, rng);
    // Rails that carry the jaws, behind them, on two posts.
    for height in [0.10, 0.12] {
        let center = [0.0, -0.058, height];
        facets.extend(cylinder(center, 0, [-0.12, 0.12], 0.004, METAL));
    }
    for x in [-0.128, 0.112] {
        let (low, high) = ([x, -0.068, 0.012], [x + 0.016, -0.048, 0.135]);
        facets.extend(dressed_block(low, high, FRAME, rng));
    }
    // Bearings of the roller.
    for y in [-0.056, 0.048] {
        let (low, high) = ([-0.012, y, 0.012], [0.012, y + 0.008, 0.062]);
        facets.extend(dressed_block(low, high, DARK, rng));
    }
    // Housings. The second one holds a motor whose shaft is inside.
    facets.extend(dressed_block(
        [0.07, -0.04, 0.012],
        [0.135, 0.04, 0.05],
        DARK,
        rng,
    ));
    facets.extend(dressed_block(
        [-0.135, -0.04, 0.012],
        [-0.07, 0.04, 0.05],
        DARK,
        rng,
    ));
    facets
}

/// The shape of one jaw with its sleeve on the rails.
fn jaw(rng: &mut StdRng) -> Vec<Facet> {
    let mut facets = dressed_block([-0.008, -0.045, -0.016], [0.008, 0.045, 0.016], JAW, rng);
    // The arm to the rails, and the sleeve on them.
    facets.extend(dressed_block(
        [-0.007, -0.058, -0.012],
        [0.007, -0.045, 0.022],
        METAL,
        rng,
    ));
    for height in [-0.01, 0.01] {
        let center = [0.0, -0.058, height];
        facets.extend(cylinder(center, 0, [-0.014, 0.014], 0.0065, DARK));
    }
    facets
}

/// The shape of the roller with its label and hub.
fn roller(rng: &mut StdRng) -> Vec<Facet> {
    let mut facets = cylinder([0.0; 3], 1, [-0.046, 0.046], ROLLER_RADIUS, BLUE);
    facets.extend(cylinder([0.0; 3], 1, [-0.056, 0.060], 0.005, METAL));
    // A label around part of the roll, and a slotted hub on its end.
    let outside = ROLLER_RADIUS - 0.001;
    for (turn, wide, color) in [
        (0.3_f64, 0.012, PAPER),
        (2.2, 0.004, DARK),
        (4.4, 0.007, PAPER),
    ] {
        let patch = dressed_block(
            [-wide, -0.030, outside],
            [wide, 0.020, ROLLER_RADIUS + 0.0008],
            color,
            rng,
        );
        let around = Isometry3::rotation(Vector3::y() * turn);
        facets.extend(placed(patch, &around));
    }
    facets.extend(dressed_block(
        [-0.016, 0.046, -0.006],
        [0.016, 0.049, 0.006],
        DARK,
        rng,
    ));
    facets
}

/// What the pump and the heater do to the two sensors.
fn channels() -> ChannelDesign {
    let output = |id: &str, quantity: &str| OutputInfo {
        id: id.into(),
        quantity: quantity.into(),
        unit: "fraction".into(),
        range: [0.0, 1.0],
        safe: 0.0,
        rate: 20.0,
        delay: 0.05,
    };
    let input = |id: &str, quantity: &str, unit: &str, range, delay| InputInfo {
        id: id.into(),
        quantity: quantity.into(),
        unit: unit.into(),
        range,
        rate: 10.0,
        delay,
    };
    ChannelDesign {
        outputs: vec![output("out1", "flow"), output("out2", "heat")],
        inputs: vec![
            SensorDesign {
                info: input("in1", "temperature", "celsius", [-10.0, 180.0], 0.2),
                rest: 22.0,
                gains: vec![0.0, 120.0],
                slowness: 6.0,
            },
            SensorDesign {
                info: input("in2", "pressure", "kilopascal", [-20.0, 120.0], 0.05),
                rest: 0.0,
                gains: vec![60.0, 0.0],
                slowness: 0.3,
            },
        ],
    }
}

/// How the motors turn the two parts that can be seen.
#[derive(Clone, Copy)]
struct Gears {
    /// Meters of a jaw for one radian of its motor.
    pitch: f64,
    /// Radians of the roller for one radian of its motor.
    roller: f64,
    /// Stops of the three motors, in radians.
    stops: [[f64; 2]; 3],
}

/// Returns the machine with sliding parts. `seed` changes only where the marks on its surface are.
pub fn sliding_machine(seed: u64) -> ArmDesign {
    let gears = Gears {
        pitch: PITCH,
        roller: 1.0,
        stops: [[-2.2, 2.2], [-3.0, 3.0], [-3.0, 3.0]],
    };
    built(seed, gears)
}

/// The same machine with a fine screw and a gear: each part needs several turns of its
/// motor from one stop to the other.
pub fn screw_machine(seed: u64) -> ArmDesign {
    let gears = Gears {
        pitch: PITCH / 4.0,
        roller: 0.25,
        stops: [[-8.8, 8.8], [-10.0, 10.0], [-3.0, 3.0]],
    };
    built(seed, gears)
}

/// Builds the machine with sliding parts with the given gears and stops.
fn built(seed: u64, gears: Gears) -> ArmDesign {
    let mut rng = StdRng::seed_from_u64(seed);
    let base = Isometry3::rotation(Vector3::z() * YAW.to_radians());
    let geared = |motor, ratio| Follow::Geared {
        motor,
        ratio,
        offset: 0.0,
    };
    // The third motor has no joint: what it turns cannot be seen.
    let linkage = Linkage {
        stops: gears.stops.to_vec(),
        start: vec![0.0; 3],
        follows: vec![
            geared(0, gears.pitch),
            geared(0, -gears.pitch),
            geared(1, gears.roller),
        ],
    };
    let ranges = linkage.ranges();
    let joint = |index: usize, kind, place: [f64; 3], axis| Joint {
        name: format!("joint {}", index + 1),
        parent: LinkId(0),
        child: LinkId(index + 1),
        kind: Learned::verified(kind, 0.0),
        origin: Learned::verified(
            base * Isometry3::translation(place[0], place[1], place[2]),
            0.0,
        ),
        axis: Learned::verified(axis, 0.0),
        range: Learned::verified(ranges[index], 0.0),
        drive: Drive::Active,
    };
    let capsule = |index: usize, a: Point3<f64>, b: Point3<f64>, radius| Link {
        name: format!("part {index}"),
        points: vec![],
        shape: vec![(a, b, radius)],
        body: None,
        weight: None,
    };
    let along_y = |index, half: f64, radius| {
        let [a, b] = [-half, half].map(|y| Point3::new(0.0, y, 0.0));
        capsule(index, a, b, radius)
    };
    let low = [-0.13, 0.13].map(|x| base * Point3::new(x, 0.0, 0.03));
    let mut mechanism = Mechanism {
        links: vec![
            capsule(0, low[0], low[1], 0.03),
            along_y(1, 0.045, 0.012),
            along_y(2, 0.045, 0.012),
            along_y(3, 0.046, f64::from(ROLLER_RADIUS)),
        ],
        joints: vec![
            joint(
                0,
                JointKind::Sliding,
                [-JAW_AT, 0.0, JAW_HEIGHT],
                Vector3::x(),
            ),
            joint(
                1,
                JointKind::Sliding,
                [JAW_AT, 0.0, JAW_HEIGHT],
                Vector3::x(),
            ),
            joint(
                2,
                JointKind::Rotating,
                [0.0, 0.0, ROLLER_HEIGHT],
                Vector3::y(),
            ),
        ],
        millimeters_per_unit: Some(Learned::verified(1000.0, 0.0)),
        ..Default::default()
    };
    mechanism.actuators = (1..=3)
        .map(|number| Actuator {
            address: MotorAddress(number.to_string()),
            reports_position: true,
            reports_load: true,
            torque_limit: Some(1.0),
            speed_limit: Some(3.0),
        })
        .collect();
    for (index, follow) in linkage.follows.iter().enumerate() {
        if let Follow::Geared { motor, ratio, .. } = *follow {
            let joint = JointId(index);
            mechanism.actuation.terms.push(ActuationTerm {
                motor: mechanism.actuators[motor].address.clone(),
                joint,
                ratio,
            });
            mechanism.actuation.joint_offsets.insert(joint, 0.0);
        }
    }
    debug_assert!(mechanism.validate().is_ok());
    let mesh = vec![
        placed(frame(&mut rng), &base),
        jaw(&mut rng),
        jaw(&mut rng),
        roller(&mut rng),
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
        channels: channels(),
    }
}
