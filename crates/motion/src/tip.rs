//! The points at the far ends of the machine.

use mechanism::{LinkId, Mechanism, link_poses, solve_passive};
use nalgebra::Point3;

/// A far end of the machine, such as a hand or a fingertip.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tip {
    pub link: LinkId,
    /// Place in the frame of the link.
    pub point: Point3<f64>,
}

/// The end of the link that has the most joints between it and the base. The moving
/// part of the gripper does not count, so that the tip stays where it is when the
/// gripper opens.
pub fn find_tip(mechanism: &Mechanism) -> Option<Tip> {
    let order = mechanism.joints_from_root().ok()?;
    let mut depth = vec![0; mechanism.links.len()];
    let gripper = mechanism.gripper.map(|gripper| gripper.joint);
    let arm = order.iter().filter(|id| Some(**id) != gripper);
    for joint in arm.map(|id| &mechanism.joints[id.0]) {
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

/// Every far end of the machine, in the order of the links. A machine that is one
/// chain has the one of `find_tip`. A branched one has the end of each link that
/// moves and carries no other.
pub fn find_tips(mechanism: &Mechanism) -> Vec<Tip> {
    let gripper = mechanism.gripper.map(|gripper| gripper.joint.0);
    let joints = || {
        let all = mechanism.joints.iter().enumerate();
        all.filter(move |(index, _)| Some(*index) != gripper)
    };
    let carried = |link: usize| joints().filter(move |(_, joint)| joint.parent.0 == link);
    let branched = (0..mechanism.links.len()).any(|link| carried(link).count() > 1);
    if !branched {
        return find_tip(mechanism).into_iter().collect();
    }
    let driven = |index: usize| {
        let terms = &mechanism.actuation.terms;
        terms.iter().any(|term| term.joint.0 == index)
    };
    let moves = |mut link: usize| {
        while let Some((index, joint)) = joints().find(|(_, joint)| joint.child.0 == link) {
            if driven(index) {
                return true;
            }
            link = joint.parent.0;
        }
        false
    };
    let ends = (0..mechanism.links.len())
        .filter(|&link| carried(link).next().is_none() && moves(link))
        // The moving part of the gripper is no end of its own.
        .filter(|&link| gripper.is_none_or(|j| mechanism.joints[j].child.0 != link));
    ends.filter_map(|link| {
        let (_, end, _) = *mechanism.links[link].shape.last()?;
        Some(Tip {
            link: LinkId(link),
            point: end,
        })
    })
    .collect()
}

impl Tip {
    /// Place of the tip in the root frame.
    pub fn place(&self, mechanism: &Mechanism, positions: &[f64]) -> Option<Point3<f64>> {
        let poses = link_poses(mechanism, &solve_passive(mechanism, positions)).ok()?;
        Some(poses[self.link.0] * self.point)
    }
}
