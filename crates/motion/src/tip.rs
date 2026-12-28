//! The point at the far end of the arm.

use mechanism::{LinkId, Mechanism, link_poses};
use nalgebra::Point3;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tip {
    pub link: LinkId,
    /// Place in the frame of the link.
    pub point: Point3<f64>,
}

/// The end of the link that has the most joints between it and the base.
pub fn find_tip(mechanism: &Mechanism) -> Option<Tip> {
    let order = mechanism.joints_from_root().ok()?;
    let mut depth = vec![0; mechanism.links.len()];
    for joint in order.iter().map(|id| &mechanism.joints[id.0]) {
        depth[joint.child.0] = depth[joint.parent.0] + 1;
    }
    let link = (0..depth.len())
        .filter(|&link| !mechanism.links[link].shape.is_empty())
        .max_by_key(|&link| depth[link])?;
    let (_, end, _) = *mechanism.links[link].shape.last()?;
    Some(Tip {
        link: LinkId(link),
        point: end,
    })
}

impl Tip {
    /// Place of the tip in the root frame.
    pub fn place(&self, mechanism: &Mechanism, positions: &[f64]) -> Option<Point3<f64>> {
        let poses = link_poses(mechanism, positions).ok()?;
        Some(poses[self.link.0] * self.point)
    }
}
