//! Carries what was learned or set after the calculation over to a new model: joint limits,
//! the gripper, the cameras, the boxes and the floor. A new calculation can move the base
//! frame and change the unit of length a little.

use super::numbers::number_in;
use estimator::Fit;
use mechanism::{Gripper, JointId, JointKind, Mechanism};
use nalgebra::{Isometry3, Point3};
use serde::{Deserialize, Serialize};

/// The reason that `to_mechanism` gives for a range that no limit search measured.
const NOT_MEASURED: &str = "the limits are not measured yet";

/// Where an answer lies: its cameras in the base frame, and its points in one common frame.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Placement {
    /// The place of each camera in the frame of the base. `None` for one that saw too little.
    pub cameras: Vec<Option<Isometry3<f64>>>,
    pub points: Vec<Option<Point3<f64>>>,
}

impl Placement {
    /// `model` is `to_mechanism` of `fit`, with all its cameras.
    pub fn of(fit: &Fit, model: &Mechanism) -> Option<Self> {
        let cameras = model.cameras.iter();
        let cameras: Vec<_> = cameras
            .map(|camera| camera.pose.is_known().then_some(camera.pose.value))
            .collect();
        cameras.iter().any(Option::is_some).then(|| Self {
            cameras,
            points: fit.points.clone(),
        })
    }

    /// The first camera that has a place in both, and the two places.
    fn shared(&self, new: &Self) -> Option<[Isometry3<f64>; 2]> {
        let mut pairs = self.cameras.iter().zip(&new.cameras);
        pairs.find_map(|(old, new)| Some([(*old)?, (*new)?]))
    }

    /// Whether a camera tells where the two frames lie.
    pub fn is_comparable(&self, new: &Self) -> bool {
        self.shared(new).is_some()
    }

    /// How many units of `new` one unit of `self` is. The distances between points tell it,
    /// because the frame of the points can change.
    pub fn scale_to(&self, new: &Self) -> f64 {
        let pairs = self.points.iter().zip(&new.points);
        let pairs: Vec<_> = pairs
            .filter_map(|(old, new)| Some(((*old)?, (*new)?)))
            .collect();
        let others = pairs.iter().skip(pairs.len() / 2);
        let mut shares: Vec<f64> = pairs
            .iter()
            .zip(others)
            .map(|(a, b)| (b.1 - a.1).norm() / (b.0 - a.0).norm())
            .filter(|share| share.is_finite())
            .collect();
        shares.sort_by(f64::total_cmp);
        shares.get(shares.len() / 2).copied().unwrap_or(1.0)
    }

    /// Takes a point of the old base frame into the new one. Both must be comparable.
    pub fn moved(&self, new: &Self, point: Point3<f64>) -> Point3<f64> {
        let Some([before, now]) = self.shared(new) else {
            return point;
        };
        now * (before.inverse_transform_point(&point) * self.scale_to(new))
    }
}

/// The joint turn or slide for one turn of its first motor.
fn ratio(model: &Mechanism, joint: usize) -> Option<f64> {
    let mut terms = model.actuation.terms.iter();
    terms
        .find(|term| term.joint == JointId(joint))
        .map(|term| term.ratio)
}

/// Gives `new` the measured limits and the gripper of `old`. A position of a joint keeps the
/// motor position that it had.
pub fn settings(old: &Mechanism, from: &Placement, new: &mut Mechanism, to: &Placement) {
    let factor = |new: &Mechanism, i: usize, j: usize| match (ratio(old, i), ratio(new, j)) {
        (Some(a), Some(b)) if a != 0.0 => b / a,
        _ if new.joints[j].kind.value == JointKind::Sliding => from.scale_to(to),
        _ => 1.0,
    };
    let mut gripper = None;
    for j in 0..new.joints.len() {
        let Some(i) = number_in(new, old, j) else {
            continue;
        };
        let factor = factor(new, i, j);
        let range = &old.joints[i].range;
        if range.is_known() || range.reason.as_deref() != Some(NOT_MEASURED) {
            let mut moved = range.clone();
            moved.value = range.value.map(|end| end * factor);
            moved.value.sort_by(f64::total_cmp);
            moved.deviation = range.deviation.map(|d| d * factor.abs());
            new.joints[j].range = moved;
        }
        if let Some(own) = old.gripper.as_ref().filter(|g| g.joint == JointId(i)) {
            gripper = Some(Gripper {
                joint: JointId(j),
                open: own.open * factor,
                closed: own.closed * factor,
            });
        }
    }
    new.gripper = gripper;
}

/// The cameras of `old`, which may have new places since the recording, in the new frame.
pub fn cameras(old: &Mechanism, from: &Placement, new: &mut Mechanism, to: &Placement) {
    let shared = from.shared(to);
    let turn = shared.map_or_else(Isometry3::identity, |[old, new]| new * old.inverse());
    new.cameras = old.cameras.clone();
    for camera in &mut new.cameras {
        let pose = camera.pose.value;
        let shift = from.moved(to, pose.translation.vector.into()).coords;
        camera.pose.value = Isometry3::from_parts(shift.into(), turn.rotation * pose.rotation);
    }
}

/// Boxes and floor in the new frame. A box grows to hold its turned corners, so that it never
/// covers less than before.
pub fn space(
    boxes: &mut [[[f64; 3]; 2]],
    floor: &mut Option<f64>,
    from: &Placement,
    to: &Placement,
) {
    for corners in boxes {
        let [a, b] = *corners;
        let moved = (0..8).map(|n| {
            let pick = |axis: usize| if n >> axis & 1 == 0 { a[axis] } else { b[axis] };
            from.moved(to, Point3::new(pick(0), pick(1), pick(2)))
        });
        let (mut low, mut high) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for corner in moved {
            for axis in 0..3 {
                low[axis] = low[axis].min(corner[axis]);
                high[axis] = high[axis].max(corner[axis]);
            }
        }
        *corners = [low, high];
    }
    *floor = floor.map(|height| from.moved(to, Point3::new(0.0, 0.0, height)).z);
}

#[cfg(test)]
mod tests {
    use super::*;
    use mechanism::Learned;

    fn placement(shift: f64, scale: f64) -> Placement {
        Placement {
            cameras: vec![Some(Isometry3::translation(shift, 0.0, 0.0))],
            points: vec![Some(Point3::origin()), None, Some([0.0, 0.0, scale].into())],
        }
    }

    #[test]
    fn a_camera_without_a_place_does_not_move_the_boxes() {
        let (mut from, mut to) = (placement(0.0, 1.0), placement(0.5, 2.0));
        // Camera 0 has a place in only one of the two answers.
        from.cameras
            .insert(0, Some(Isometry3::translation(9.0, 0.0, 0.0)));
        to.cameras.insert(0, None);
        let moved = from.moved(&to, Point3::new(1.0, 1.0, 1.0));
        assert_eq!(moved, Point3::new(2.5, 2.0, 2.0));
        to.cameras.truncate(1);
        assert!(!from.is_comparable(&to));
    }

    #[test]
    fn boxes_and_floor_follow_the_frame_and_the_unit() {
        let (from, to) = (placement(0.0, 1.0), placement(0.5, 2.0));
        let mut boxes = [[[0.0, 0.0, 0.0], [1.0, 1.0, 1.0]]];
        let mut floor = Some(-0.25);
        space(&mut boxes, &mut floor, &from, &to);
        assert_eq!(boxes, [[[0.5, 0.0, 0.0], [2.5, 2.0, 2.0]]]);
        assert_eq!(floor, Some(-0.5));
    }

    #[test]
    fn measured_limits_and_the_gripper_stay_at_their_motor_positions() {
        let mut old = sim::design_by_name("desktop").unwrap().mechanism;
        old.joints[0].range = Learned::estimated([-1.0, 1.0], 0.1);
        old.joints[1].range = Learned::unknown([-0.5, 0.5], NOT_MEASURED);
        let range = old.joints[1].range.value;
        old.gripper = Some(Gripper {
            joint: JointId(0),
            open: 1.0,
            closed: 0.0,
        });
        let mut new = old.clone();
        new.gripper = None;
        for term in &mut new.actuation.terms {
            term.ratio *= 2.0;
        }
        new.joints[0].range = Learned::unknown([0.0, 0.1], NOT_MEASURED);
        new.joints[1].range = Learned::unknown([0.0, 0.1], NOT_MEASURED);
        let place = placement(0.0, 1.0);
        settings(&old, &place, &mut new, &place);
        assert_eq!(new.joints[0].range.value, [-2.0, 2.0]);
        assert_eq!(range, [-0.5, 0.5]);
        // Never measured: the new visited range stays.
        assert_eq!(new.joints[1].range.value, [0.0, 0.1]);
        assert_eq!(new.gripper.unwrap().open, 2.0);
    }
}
