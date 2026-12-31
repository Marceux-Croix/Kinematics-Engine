//! Puts a simulated arm on a straight rail: the rail stands on the table, and a new first
//! motor slides a carriage with the whole arm along it.

use crate::{
    ArmDesign, Facet, Mesh,
    solids::{Color, DARK, METAL, dressed_block},
};
use mechanism::{
    ActuationMap, ActuationTerm, Actuator, Drive, Joint, JointId, JointKind, Learned, Link, LinkId,
    MotorAddress,
};
use nalgebra::{Isometry3, Point3, Vector3};
use rand::{SeedableRng, rngs::StdRng};

/// The carriage goes this far to each side, in lengths of the arm.
const TRAVEL: f64 = 0.4;
/// Meters of the carriage for one radian of its motor, in lengths of the arm: a belt drive.
/// It is 0.02 m for an arm of 0.4 m.
const PITCH: f64 = 0.05;
const FRAME: Color = [0.28, 0.32, 0.36];
/// Makes the marks on the rail and the carriage the same in every run.
const MARKS: u64 = 7;

/// Sizes of the rail and the carriage, in meters. `x` is the direction of travel.
struct Sizes {
    /// Middle of the foot of the arm, in the frame of the carriage.
    middle: [f64; 2],
    /// Half of the length and of the width of the carriage plate.
    half: [f64; 2],
    /// Thickness of the base plate, height of the two rails, thickness of the carriage.
    plate: f64,
    bar: f64,
    top: f64,
    travel: f64,
}

impl Sizes {
    fn new(foot: [Point3<f64>; 2], reach: f64) -> Self {
        let [low, high] = foot;
        let margin = 0.02 * reach;
        Self {
            middle: [(low.x + high.x) / 2.0, (low.y + high.y) / 2.0],
            half: [
                (high.x - low.x) / 2.0 + margin,
                (high.y - low.y) / 2.0 + margin,
            ],
            plate: 0.02 * reach,
            bar: 0.03 * reach,
            top: 0.025 * reach,
            travel: TRAVEL * reach,
        }
    }

    /// Height of the upper face of the carriage above the table.
    fn deck(&self) -> f64 {
        self.plate + self.bar + self.top
    }

    /// Half of the length of the base plate, which the carriage never leaves.
    fn run(&self) -> f64 {
        self.travel + self.half[0] + 4.0 * self.plate
    }
}

/// A block with marks between two opposite corners, in meters.
fn marked(low: [f64; 3], high: [f64; 3], color: Color, rng: &mut StdRng) -> Vec<Facet> {
    let single = |corner: [f64; 3]| corner.map(|value| value as f32);
    dressed_block(single(low), single(high), color, rng)
}

/// The fixed base: the plate on the table, two rails, a stop at each end and the housing
/// of the motor behind one of them.
fn rail(sizes: &Sizes, rng: &mut StdRng) -> Vec<Facet> {
    let [x, y] = sizes.middle;
    let [_, wide] = sizes.half;
    let (run, plate, bar) = (sizes.run(), sizes.plate, sizes.bar);
    let mut facets = marked(
        [x - run, y - wide - plate, 0.0],
        [x + run, y + wide + plate, plate],
        FRAME,
        rng,
    );
    for side in [-1.0, 1.0] {
        let center = y + side * 0.7 * wide;
        let low = [x - run, center - bar / 2.0, plate];
        let high = [x + run, center + bar / 2.0, plate + bar];
        facets.extend(marked(low, high, METAL, rng));
    }
    // The toothed belt between the rails.
    facets.extend(marked(
        [x - run, y - 0.1 * wide, plate],
        [x + run, y + 0.1 * wide, plate + 0.3 * bar],
        DARK,
        rng,
    ));
    for side in [-1.0, 1.0] {
        let inner = x + side * (sizes.travel + sizes.half[0]);
        let outer = inner + side * 2.0 * plate;
        let low = [inner.min(outer), y - wide, plate];
        let high = [inner.max(outer), y + wide, plate + bar + sizes.top];
        facets.extend(marked(low, high, DARK, rng));
    }
    let housing = [x + run, x + run + 8.0 * plate];
    facets.extend(marked(
        [housing[0], y - 0.6 * wide, 0.0],
        [housing[1], y + 0.6 * wide, sizes.deck() + 3.0 * plate],
        DARK,
        rng,
    ));
    facets
}

/// The carriage plate under the foot of the arm, in the frame of the carriage, whose
/// height `floor` is that of the lowest point of the foot.
fn carriage(sizes: &Sizes, floor: f64, rng: &mut StdRng) -> Vec<Facet> {
    let [x, y] = sizes.middle;
    let [long, wide] = sizes.half;
    marked(
        [x - long, y - wide, floor - sizes.top],
        [x + long, y + wide, floor],
        METAL,
        rng,
    )
}

/// Two opposite corners around the shape of a link.
fn bounds(facets: &[Facet]) -> [Point3<f64>; 2] {
    let corners = facets.iter().flat_map(|facet| facet.corners);
    let nowhere = [f64::INFINITY, -f64::INFINITY].map(|v| Point3::new(v, v, v));
    corners.fold(nowhere, |[low, high], corner| {
        let corner = corner.cast::<f64>();
        [low.inf(&corner), high.sup(&corner)]
    })
}

/// Returns the arm on a rail. The base of the arm becomes the carriage, joint 0 slides it
/// along x, and every other joint, link and motor moves up by one number. A design without
/// a true shape comes back unchanged. The arm must have one motor for each joint.
pub(crate) fn on_a_rail(mut design: ArmDesign) -> ArmDesign {
    let Some(mesh) = &design.mesh else {
        return design;
    };
    let reach = design.reach();
    let mut links = mesh.0.as_ref().clone();
    let foot = bounds(&links[0]);
    let sizes = Sizes::new(foot, reach);
    let floor = foot[0].z;
    let mut rng = StdRng::seed_from_u64(MARKS);
    // The plate goes after the foot, so that the usual color of the arm stays its own.
    links[0].extend(carriage(&sizes, floor, &mut rng));
    links.insert(0, rail(&sizes, &mut rng));
    design.mesh = Some(Mesh::new(links));
    add_slide(&mut design, &sizes, sizes.deck() - floor, PITCH * reach);
    for sticker in &mut design.stickers {
        sticker.link += 1;
    }
    design.masses[1] += 2.0 * design.masses[0];
    design.masses.insert(0, 4.0 * design.masses[0]);
    design.start.insert(0, 0.0);
    design.sticky = design
        .sticky
        .map(|(joint, place, torque)| (joint + 1, place, torque));
    debug_assert!(design.mechanism.validate().is_ok());
    design
}

/// Adds the rail link and its sliding joint in front of the chain. `height` is that of the
/// carriage frame above the table.
fn add_slide(design: &mut ArmDesign, sizes: &Sizes, height: f64, pitch: f64) {
    let arm = &mut design.mechanism;
    let [x, y] = sizes.middle;
    let radius = (sizes.plate + sizes.bar) / 2.0;
    let [start, end] = [-1.0, 1.0].map(|side| Point3::new(x + side * sizes.run(), y, radius));
    arm.links.insert(
        0,
        Link {
            name: "rail".into(),
            points: vec![],
            shape: vec![(start, end, radius)],
            body: None,
            weight: None,
        },
    );
    arm.links[1].name = "carriage".into();
    for joint in &mut arm.joints {
        joint.parent = LinkId(joint.parent.0 + 1);
        joint.child = LinkId(joint.child.0 + 1);
    }
    arm.joints.insert(
        0,
        Joint {
            name: "rail".into(),
            parent: LinkId(0),
            child: LinkId(1),
            kind: Learned::verified(JointKind::Sliding, 0.0),
            origin: Learned::verified(Isometry3::translation(0.0, 0.0, height), 0.0),
            axis: Learned::verified(Vector3::x(), 0.0),
            range: Learned::verified([-sizes.travel, sizes.travel], 0.0),
            drive: Drive::Active,
        },
    );
    // Motor `i` turns joint `i`, so the motors are numbered again.
    let slider = Actuator {
        address: MotorAddress(String::new()),
        ..arm.actuators[0].clone()
    };
    arm.actuators.insert(0, slider);
    let old = std::mem::take(&mut arm.actuation);
    let mut map = ActuationMap::default();
    for (index, actuator) in arm.actuators.iter_mut().enumerate() {
        actuator.address = MotorAddress((index + 1).to_string());
        arm.joints[index].name = match index {
            0 => "rail".into(),
            _ => format!("joint {index}"),
        };
        let before = index.checked_sub(1);
        let ratio = before.map_or(pitch, |joint| old.terms[joint].ratio);
        let offset = before.and_then(|joint| old.joint_offsets.get(&JointId(joint)).copied());
        map.terms.push(ActuationTerm {
            motor: actuator.address.clone(),
            joint: JointId(index),
            ratio,
        });
        map.joint_offsets
            .insert(JointId(index), offset.unwrap_or(0.0));
    }
    arm.actuation = map;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Clock, HardTable, SimMotorBus, SimWorld, cr10, pressing::Gears, so101};
    use device::MotorBus;
    use mechanism::link_poses;
    use std::time::Duration;

    fn arms() -> [ArmDesign; 2] {
        [so101(), cr10()]
    }

    #[test]
    fn the_arm_on_a_rail_is_a_valid_machine_with_one_more_moving_link() {
        for bare in arms() {
            let design = on_a_rail(bare.clone());
            design.mechanism.validate().unwrap();
            let count = bare.mechanism.links.len() + 1;
            assert_eq!(design.mechanism.links.len(), count);
            assert_eq!(design.masses.len(), count);
            assert_eq!(design.mesh.as_ref().unwrap().0.len(), count);
            assert_eq!(design.start.len(), count - 1);
            assert_eq!(design.mechanism.actuators.len(), count - 1);
            assert_eq!(design.mechanism.joints[0].kind.value, JointKind::Sliding);
            let [low, high] = design.mechanism.joints[0].range.value;
            assert!((high - 0.4 * bare.reach()).abs() < 1e-9 && low == -high);
            // The arm itself keeps its shape.
            let pose = |design: &ArmDesign| {
                let poses = link_poses(&design.mechanism, &design.start).unwrap();
                poses.last().unwrap().translation.vector
            };
            let raised = pose(&design) - pose(&bare);
            assert!(raised.x.abs() < 1e-9 && raised.y.abs() < 1e-9 && raised.z > 0.0);
        }
    }

    #[test]
    fn the_start_pose_is_free() {
        for design in arms().map(on_a_rail) {
            let arm = &design.mechanism;
            for mix in 0..1_u32 << arm.joints.len() {
                let turn = |(index, start): (usize, &f64)| {
                    let joint = &arm.joints[index];
                    let room = match joint.kind.value {
                        JointKind::Sliding => joint.range.value[1],
                        _ => 0.5,
                    };
                    let side = if mix >> index & 1 == 0 { -room } else { room };
                    let [low, high] = joint.range.value;
                    assert!((low..=high).contains(&(start + side)));
                    start + side
                };
                let joints: Vec<f64> = design.start.iter().enumerate().map(turn).collect();
                let poses = link_poses(arm, &joints).unwrap();
                for (link, pose) in arm.links.iter().zip(poses).skip(2) {
                    let (start, end, radius) = link.shape[0];
                    let low = (pose * start).z.min((pose * end).z) - radius;
                    assert!(low > 0.0, "{}: {low} at {joints:?}", link.name);
                }
            }
        }
    }

    fn settle(world: &SimWorld) {
        for _ in 0..500 {
            world.clock().wait(Duration::from_millis(20));
            world.truth();
        }
    }

    #[test]
    fn the_first_motor_slides_the_whole_arm_to_its_stops() {
        for bare in arms() {
            let design = on_a_rail(bare.clone());
            let pitch = 0.05 * bare.reach();
            let travel = 0.4 * bare.reach();
            let world = SimWorld::new(design, Clock::manual());
            let mut bus = SimMotorBus::new(world.clone());
            let motors = bus.scan().unwrap();
            // The motor needs more than one turn from stop to stop.
            assert!(motors[0].range[1] > travel / pitch);
            let start = world.truth().link_poses;
            bus.set_goal(&motors[0].id, 2.0).unwrap();
            settle(&world);
            let now = world.truth().link_poses;
            for link in 1..now.len() {
                let moved = now[link].translation.vector - start[link].translation.vector;
                let away = (moved - Vector3::x() * 2.0 * pitch).norm();
                assert!(away < 1e-4, "link {link} moved by {moved}");
            }
            assert!((now[0].translation.vector).norm() < 1e-12);
            // The weight of the arm does not push along a level rail.
            let load = bus.read(&motors[0].id).unwrap().load.unwrap();
            assert!(load.abs() < 0.01, "{load}");
            bus.set_goal(&motors[0].id, motors[0].range[1]).unwrap();
            settle(&world);
            assert!((world.truth().joints[0] - travel).abs() < 1e-9);
        }
    }

    #[test]
    fn a_hard_table_does_not_move_a_free_carriage() {
        for design in arms().map(on_a_rail) {
            let world = SimWorld::new(design, Clock::manual());
            world.put_on(HardTable::desk(), Gears::hobby());
            settle(&world);
            assert!(world.truth().joints[0].abs() < 1e-3);
        }
    }
}
