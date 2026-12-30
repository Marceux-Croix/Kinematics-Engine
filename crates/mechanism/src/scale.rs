//! Gives the mechanism its size from one length that the user measured.

use crate::{JointId, JointKind, Learned, Mechanism, kinematics::link_poses};
use nalgebra::{Point3, Vector3};
use thiserror::Error;

/// Why a measured length cannot set the size of the machine.
#[derive(Debug, Error, PartialEq)]
pub enum ScaleError {
    #[error("the length must be more than zero")]
    NotALength,
    #[error("these two joints cannot be used, because their axes meet or are not known")]
    NoDistance,
}

/// Axes nearer than this share of the arm's size cannot set its scale.
const TOO_NEAR: f64 = 0.05;

impl Mechanism {
    /// Pairs of neighboring turning joints whose axes lie apart, with the distance between
    /// the axes in the units of the mechanism. A person can measure this distance
    /// on the arm, from the center of one joint to the center of the next.
    pub fn measurable_distances(&self) -> Vec<([JointId; 2], f64)> {
        let all: Vec<_> = (0..self.joints.len())
            .flat_map(|a| (0..self.joints.len()).map(move |b| [JointId(a), JointId(b)]))
            .filter(|[a, b]| self.joints[a.0].child == self.joints[b.0].parent)
            .filter_map(|pair| Some((pair, self.axis_distance(pair)?)))
            .collect();
        let size: f64 = self
            .joints
            .iter()
            .map(|joint| joint.origin.value.translation.vector.norm())
            .sum();
        all.into_iter()
            .filter(|(_, distance)| *distance > TOO_NEAR * size)
            .collect()
    }

    /// Sets the scale from the measured distance between the axes of two
    /// neighboring joints.
    pub fn set_measured(&mut self, pair: [JointId; 2], millimeters: f64) -> Result<(), ScaleError> {
        if !millimeters.is_finite() || millimeters <= 0.0 {
            return Err(ScaleError::NotALength);
        }
        let known = self.measurable_distances();
        let (_, distance) = known
            .into_iter()
            .find(|(known, _)| *known == pair)
            .ok_or(ScaleError::NoDistance)?;
        let error = self.joints[pair[1].0].origin.deviation.unwrap_or(0.0);
        let scale = millimeters / distance;
        // The weights were calculated with the old size.
        self.links.iter_mut().for_each(|link| link.weight = None);
        self.millimeters_per_unit = Some(Learned::estimated(scale, scale * error / distance));
        Ok(())
    }

    /// The shortest distance between two joint axes at joint position zero.
    fn axis_distance(&self, pair: [JointId; 2]) -> Option<f64> {
        let poses = link_poses(self, &vec![0.0; self.joints.len()]).ok()?;
        let line = |id: JointId| -> Option<(Point3<f64>, Vector3<f64>)> {
            let joint = self
                .joints
                .get(id.0)
                .filter(|joint| joint.axis.is_known())
                // A sliding joint has a direction but no line to measure from.
                .filter(|joint| joint.kind.value == JointKind::Rotating)?;
            let pose = poses[joint.child.0];
            Some((pose.translation.vector.into(), pose * joint.axis.value))
        };
        let ((from, one), (to, other)) = (line(pair[0])?, line(pair[1])?);
        let between = to - from;
        let across = one.cross(&other);
        // Learned axes are never exactly parallel. Within a few degrees, the lines
        // count as parallel and their distance is taken at the joints.
        const PARALLEL: f64 = 0.1;
        Some(if across.norm() < PARALLEL {
            (between - one * between.dot(&one)).norm()
        } else {
            between.dot(&across.normalize()).abs()
        })
    }
}
