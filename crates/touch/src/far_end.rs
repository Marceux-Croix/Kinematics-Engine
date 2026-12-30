//! Finds the spot that touches: the far end of the last part, as the camera saw it.
//!
//! The tip of `motion::find_tip` is the end of the last bar. That bar reaches to the next joint
//! when there is one, such as the joint of a gripper. The seen points still reach to the end of
//! the part, so the far end comes from them (`mechanism::far_point`).

use mechanism::{LinkId, Mechanism, far_point, link_poses};
use motion::{Tip, find_tip};
use nalgebra::Point3;

/// Fewer seen points than this do not show the shape of a part.
pub(crate) const FEWEST: usize = 4;

/// Returns the far end of the last part. `None` when the machine has no part with a shape.
pub fn far_end(model: &Mechanism) -> Option<Tip> {
    let tip = find_tip(model)?;
    let points = &model.links[tip.link.0].points;
    if points.len() < FEWEST {
        return Some(tip);
    }
    let from = before(model, tip.link)?;
    let far = far_point(points.iter().map(|point| point.value), from)?;
    Some(Tip { point: far, ..tip })
}

/// The joint before the one that carries the part, in the frame of the part.
fn before(model: &Mechanism, link: LinkId) -> Option<Point3<f64>> {
    let poses = link_poses(model, &vec![0.0; model.joints.len()]).ok()?;
    let joint = model.joints.iter().find(|joint| joint.child == link)?;
    let carrier = poses[joint.parent.0].translation.vector;
    Some(poses[link.0].inverse_transform_point(&carrier.into()))
}

#[cfg(test)]
mod tests {
    use super::*;
    use mechanism::Learned;

    #[test]
    fn the_end_is_where_the_points_reach_and_not_where_the_bar_ends() {
        let mut model = sim::desktop_arm().mechanism;
        assert_eq!(far_end(&model), find_tip(&model));
        // A pen of 100 mm along the last axis, with a bar that points to the side.
        let link = &mut model.links[6];
        link.shape = vec![(Point3::origin(), Point3::new(0.02, 0.0, 0.0), 0.01)];
        let points = (0..=10).map(|n| Point3::new(0.005, 0.0, 0.01 * f64::from(n)));
        link.points = points.map(|point| Learned::estimated(point, 0.0)).collect();
        let tip = far_end(&model).unwrap();
        assert_eq!(
            (tip.link, tip.point),
            (LinkId(6), Point3::new(0.005, 0.0, 0.1))
        );
    }
}
