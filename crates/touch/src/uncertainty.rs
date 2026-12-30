//! How far the tip can be from where the model puts it.

use mechanism::{JointKind, Mechanism, link_poses};
use motion::Tip;

/// Error of an axis, in radians, that the model does not know. Joints that count as learned were
/// seldom off by more in tests.
const UNKNOWN_AXIS: f64 = 0.05;
/// Error of a place that the model does not know, as a share of the size of the machine.
const UNKNOWN_PLACE: f64 = 0.01;

/// Returns the length of the stretched chain from the first joint to the tip.
pub fn size(model: &Mechanism, tip: &Tip) -> f64 {
    let steps = chain(model, tip).into_iter().map(|joint| {
        let joint = &model.joints[joint];
        let is_first = joint.parent.0 == 0;
        match is_first {
            true => 0.0,
            false => joint.origin.value.translation.vector.norm(),
        }
    });
    steps.sum::<f64>() + tip.point.coords.norm()
}

/// Returns the usual error (one standard deviation) of the place of the tip, from the
/// uncertainties of all joints that carry it.
pub fn tip_uncertainty(model: &Mechanism, tip: &Tip) -> f64 {
    let size = size(model, tip);
    let zero = vec![0.0; model.joints.len()];
    let Ok(poses) = link_poses(model, &zero) else {
        return f64::INFINITY;
    };
    let end = poses[tip.link.0] * tip.point;
    let squares = chain(model, tip).into_iter().map(|index| {
        let joint = &model.joints[index];
        let known = |deviation: Option<f64>, usual: f64| {
            deviation.filter(|value| value.is_finite()).unwrap_or(usual)
        };
        let axis = known(joint.axis.deviation, UNKNOWN_AXIS);
        let place = known(joint.origin.deviation, UNKNOWN_PLACE * size);
        let lever = match joint.kind.value {
            JointKind::Sliding => size,
            _ => (end.coords - poses[joint.child.0].translation.vector).norm(),
        };
        (axis * lever).powi(2) + place.powi(2)
    });
    squares.sum::<f64>().sqrt()
}

/// The joints from the tip back to the base.
fn chain(model: &Mechanism, tip: &Tip) -> Vec<usize> {
    let mut link = tip.link;
    let mut chain = vec![];
    while let Some(index) = model.joints.iter().position(|joint| joint.child == link) {
        chain.push(index);
        link = model.joints[index].parent;
    }
    chain
}

#[cfg(test)]
mod tests {
    use super::*;
    use motion::find_tip;

    #[test]
    fn an_exact_model_is_certain_and_an_unknown_axis_is_not() {
        let mut model = sim::desktop_arm().mechanism;
        let tip = find_tip(&model).unwrap();
        assert!(
            (size(&model, &tip) - 0.44).abs() < 1e-9,
            "{}",
            size(&model, &tip)
        );
        assert_eq!(tip_uncertainty(&model, &tip), 0.0);
        model.joints[1].axis.deviation = None;
        let one = tip_uncertainty(&model, &tip);
        assert!((one - 0.05 * 0.39).abs() < 1e-9, "{one}");
        model.joints[2].origin.deviation = None;
        assert!(tip_uncertainty(&model, &tip) > one);
    }
}
