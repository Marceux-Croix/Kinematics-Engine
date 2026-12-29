//! How far the search for a limit goes. It is measured at the joints, so that a gear
//! or a screw does not end it early.

use mechanism::{JointKind, Mechanism, link_poses};
use nalgebra::Point3;

/// The farthest way of a motor, in its own radians. `moving` names each joint of its
/// drive with what one radian of the motor moves it. A turning joint may turn `turn`
/// radians; a sliding joint may go as far as the machine is large.
pub fn farthest(
    model: &Mechanism,
    moving: impl Iterator<Item = (JointKind, f64)>,
    turn: f64,
) -> f64 {
    let size = size(model);
    let ways = moving.filter_map(|(kind, per_radian)| {
        let bound = match kind {
            JointKind::Sliding => size,
            _ => turn,
        };
        (per_radian != 0.0).then(|| bound / per_radian.abs())
    });
    let way = ways.fold(f64::INFINITY, f64::min);
    if way.is_finite() { way } else { turn }
}

/// The longest side to side way of the box that holds every part, with all joints at
/// zero.
fn size(model: &Mechanism) -> f64 {
    let zero = vec![0.0; model.joints.len()];
    let Ok(poses) = link_poses(model, &zero) else {
        return 0.0;
    };
    let ends = model.links.iter().zip(&poses).flat_map(|(link, pose)| {
        let ends = link.shape.iter().flat_map(|(a, b, _)| [*a, *b]);
        ends.map(move |end| pose * end)
    });
    let mut bounds: Option<[Point3<f64>; 2]> = None;
    for end in ends {
        let [low, high] = bounds.get_or_insert([end, end]);
        *low = low.inf(&end);
        *high = high.sup(&end);
    }
    bounds.map_or(0.0, |[low, high]| (high - low).norm())
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim::design_by_name;

    #[test]
    fn a_fine_screw_turns_its_motor_far_and_a_direct_joint_half_a_turn() {
        let model = design_by_name("screw-7").unwrap().mechanism;
        let size = size(&model);
        assert!(size > 0.2 && size < 0.6, "{size}");
        let slide = [(JointKind::Sliding, 0.0025)];
        assert!((farthest(&model, slide.into_iter(), 3.0) - size / 0.0025).abs() < 1e-9);
        let direct = [(JointKind::Rotating, -1.0)];
        assert_eq!(farthest(&model, direct.into_iter(), 3.0), 3.0);
        // A drive with two joints stops at the first that has gone far enough.
        let both = [(JointKind::Rotating, 0.25), (JointKind::Rotating, 1.0)];
        assert_eq!(farthest(&model, both.into_iter(), 3.0), 3.0);
    }
}
