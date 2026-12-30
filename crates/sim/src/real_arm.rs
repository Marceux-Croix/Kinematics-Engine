//! Builds a simulated arm from the published data of a real one.

use crate::{
    ArmDesign, Mesh,
    arm::{Segment, chain},
};
use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};

/// Place, turn (roll, pitch, yaw) and range of a joint that turns about its own z axis.
pub(crate) type JointRow = ([f64; 3], [f64; 3], [f64; 2]);
/// Two ends and a radius of a rounded bar, in the frame of its link.
pub(crate) type BarRow = ([f64; 3], [f64; 3], f64);

/// The published data of one real arm.
pub(crate) struct Data<'a> {
    pub joints: &'a [JointRow],
    /// A pose away from the table and from every stop.
    pub start: &'a [f64],
    /// Rough shape of each link for contact and weight, base first.
    pub bars: &'a [BarRow],
    /// Mass of each link in kilograms, base first.
    pub masses: &'a [f64],
    /// Torque that each motor can hold, in newton meters.
    pub rated_torque: f64,
    pub shape: &'a [u8],
    pub colors: &'a [[f32; 3]],
}

/// Makes a simulated arm from the data.
pub(crate) fn build(data: &Data) -> ArmDesign {
    let segment = |(place, turn, range): &JointRow| Segment {
        axis: Vector3::z(),
        origin: Isometry3::from_parts(
            Translation3::from(*place),
            UnitQuaternion::from_euler_angles(turn[0], turn[1], turn[2]),
        ),
        length: 0.05,
        radius: 0.02,
        range: *range,
        ratio: 1.0,
        offset: 0.0,
    };
    let mut design = chain((0.05, 0.03), data.joints.iter().map(segment).collect());
    let links = design.mechanism.links.iter_mut();
    for (link, (start, end, radius)) in links.zip(data.bars) {
        link.shape = vec![(Point3::from(*start), Point3::from(*end), *radius)];
    }
    design.start = data.start.to_vec();
    design.masses = data.masses.to_vec();
    design.rated_torque = data.rated_torque;
    design.mesh = Some(Mesh::read(data.shape, data.colors));
    design
}

/// Fails when a joint is far from the shape of the link that carries it.
#[cfg(test)]
pub(crate) fn check_joints_touch_their_links(design: &ArmDesign, farthest: f32) {
    let mesh = design.mesh.as_ref().unwrap();
    assert_eq!(mesh.0.len(), design.mechanism.links.len());
    for (link, joint) in design.mechanism.joints.iter().enumerate() {
        let place = joint.origin.value.translation.vector.cast::<f32>();
        let corners = mesh.0[link].iter().flat_map(|facet| facet.corners);
        let near = corners
            .map(|corner| (corner.coords - place).norm())
            .fold(f32::INFINITY, f32::min);
        assert!(
            near < farthest,
            "joint {link} is {near} m away from its link"
        );
    }
}

/// Fails when the start pose leaves less than `room` to a stop, or when turning all
/// joints by it in any mix of directions can bring the arm to the table.
#[cfg(test)]
pub(crate) fn check_start_is_free(design: &ArmDesign, room: f64) {
    let arm = &design.mechanism;
    for (joint, start) in arm.joints.iter().zip(&design.start) {
        let [low, high] = joint.range.value;
        assert!(
            start - room > low && start + room < high,
            "{} is near a stop",
            joint.name
        );
    }
    for mix in 0..1_u32 << arm.joints.len() {
        let turn = |(index, start): (usize, &f64)| match mix >> index & 1 {
            0 => start - room,
            _ => start + room,
        };
        let joints: Vec<f64> = design.start.iter().enumerate().map(turn).collect();
        let poses = mechanism::link_poses(arm, &joints).unwrap();
        for (link, pose) in arm.links.iter().zip(poses).skip(2) {
            let (start, end, radius) = link.shape[0];
            let low = (pose * start).z.min((pose * end).z) - radius;
            assert!(
                low > 0.0,
                "{} touches the table: {low} at {joints:?}",
                link.name
            );
        }
    }
}
