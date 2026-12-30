//! Inverse kinematics: finds joint positions that bring the tip (the far end of the
//! machine) to a point, by damped least squares (repeated small corrections, held back
//! a little so that they stay stable).

use crate::Tip;
use mechanism::{JointKind, Mechanism, MotorDrives, link_poses, passive_joints, solve_passive};
use nalgebra::{DMatrix, DVector, Point3, Vector3};

/// Result of a search for joint positions.
#[derive(Clone, Debug)]
pub struct Reached {
    pub positions: Vec<f64>,
    /// Distance that remains between the tip and the target.
    pub miss: f64,
}

/// Most corrections in one search.
const STEPS: usize = 200;
/// Largest change of one motor in one step.
const LARGEST: f64 = 0.15;

/// A miss below this fraction of the arm's reach counts as arrived.
const ARRIVED: f64 = 1e-3;
/// Other starts to try when the present pose leads nowhere.
const OTHER_STARTS: usize = 12;

/// Returns joint positions that bring the tip to `target`. Moves only joints that a
/// motor drives, those of one motor together, and keeps each inside its range. The
/// present pose is tried first. The answer is the nearest that the search finds, so
/// check `miss`. `None` when the graph or the calculation fails.
pub fn reach_point(
    mechanism: &Mechanism,
    tip: &Tip,
    target: &Point3<f64>,
    present: &[f64],
) -> Option<Reached> {
    reach_point_where(mechanism, tip, target, present, |_| true)
}

/// Like `reach_point`, but prefers joint positions that `accept` allows.
pub fn reach_point_where(
    mechanism: &Mechanism,
    tip: &Tip,
    target: &Point3<f64>,
    present: &[f64],
    accept: impl Fn(&[f64]) -> bool,
) -> Option<Reached> {
    let size = tip.place(mechanism, present)?.coords.norm();
    let motors = Motors::of(mechanism);
    let mut best = search(mechanism, &motors, tip, target, present)?;
    for attempt in 1..=OTHER_STARTS {
        let accepted = accept(&best.positions);
        if best.miss < ARRIVED * size && accepted {
            break;
        }
        let start: Vec<f64> = mechanism
            .joints
            .iter()
            .zip(1..)
            .map(|(joint, number)| {
                let [low, high] = joint.range.value;
                low + (high - low) * spread(attempt, number)
            })
            .collect();
        let start = motors.make_possible(present, &start);
        let found = search(mechanism, &motors, tip, target, &start)?;
        let better = found.miss < best.miss || !accepted;
        let arrives = found.miss < ARRIVED * size && accept(&found.positions);
        if arrives || (accepted && better) {
            best = found;
        }
    }
    Some(best)
}

/// What the motors of one machine can do, for the searches.
pub(crate) struct Motors {
    pub drives: MotorDrives,
    pub per_joint: Vec<f64>,
    pub ranges: Vec<[f64; 2]>,
}

impl Motors {
    /// Collects the motor data of `mechanism`.
    pub(crate) fn of(mechanism: &Mechanism) -> Self {
        let drives = MotorDrives::of(mechanism);
        Self {
            per_joint: drives.per_joint(),
            ranges: mechanism.joints.iter().map(|j| j.range.value).collect(),
            drives,
        }
    }

    /// A pose near `wanted` that the motors can make inside the ranges.
    pub(crate) fn make_possible(&self, from: &[f64], wanted: &[f64]) -> Vec<f64> {
        let mut pose = self.drives.possible(from, wanted);
        let still = vec![0.0; self.drives.all().len()];
        self.drives.step_within(&mut pose, &still, &self.ranges);
        pose
    }

    /// Takes a step of the drives, no motor farther than `largest`.
    pub(crate) fn step(&self, positions: &mut [f64], steps: &DVector<f64>, largest: f64) {
        let change = self.drives.effect() * steps;
        let pairs = change.iter().zip(&self.per_joint);
        let farthest = pairs.fold(0.0_f64, |most, (c, per)| most.max((c * per).abs()));
        let shrink = (largest / farthest.max(largest)).min(1.0);
        let steps = steps * shrink;
        self.drives
            .step_within(positions, steps.as_slice(), &self.ranges);
    }
}

/// Values from 0 to 1 that cover the space evenly and are always the same.
fn spread(attempt: usize, number: usize) -> f64 {
    let golden = 0.618_033_988_75_f64;
    (0.5 + attempt as f64 * golden.powi(number as i32)).fract()
}

/// One search from `start`: moves the tip toward the target step by step and returns
/// the nearest pose seen.
fn search(
    mechanism: &Mechanism,
    motors: &Motors,
    tip: &Tip,
    target: &Point3<f64>,
    start: &[f64],
) -> Option<Reached> {
    let mut positions = start.to_vec();
    let mut best: Option<Reached> = None;
    let mut damping = 0.05;
    for _ in 0..STEPS {
        let place = tip.place(mechanism, &positions)?;
        let error = target - place;
        let miss = error.norm();
        if best.as_ref().is_none_or(|best| miss < best.miss) {
            best = Some(Reached {
                positions: solve_passive(mechanism, &positions),
                miss,
            });
            damping = (damping * 0.7_f64).max(1e-4);
        } else {
            damping = (damping * 3.0).min(1.0);
        }
        if miss < 1e-6 {
            break;
        }
        let effect = tip_by_joint(mechanism, tip, &place, &positions)? * motors.drives.effect();
        let square = &effect * effect.transpose();
        let scale = square.trace().max(1e-12);
        let damped = square + DMatrix::identity(3, 3) * (damping * scale);
        let pull = damped
            .cholesky()?
            .solve(&DVector::from_column_slice(error.as_slice()));
        motors.step(&mut positions, &(effect.transpose() * pull), LARGEST);
    }
    best
}

/// Joint movement that shifts the tip by a small vector. `None` when the arm cannot
/// move its tip that way, for example outward when it is stretched out. Near such a
/// pose the movement of the joints is large, so the caller must limit it.
pub fn tip_step(
    mechanism: &Mechanism,
    tip: &Tip,
    positions: &[f64],
    shift: &Vector3<f64>,
) -> Option<Vec<f64>> {
    const DAMPING: f64 = 1e-6;
    let place = tip.place(mechanism, positions)?;
    let drives = MotorDrives::of(mechanism);
    let effect = tip_by_joint(mechanism, tip, &place, positions)? * drives.effect();
    let square = &effect * effect.transpose();
    let damping = DAMPING * square.trace().max(1e-12);
    let damped = square + DMatrix::identity(3, 3) * damping;
    let pull = damped
        .cholesky()?
        .solve(&DVector::from_column_slice(shift.as_slice()));
    let step = effect.transpose() * pull;
    /// Largest part of the shift that may go another way.
    const ASTRAY: f64 = 0.1;
    let shift = DVector::from_column_slice(shift.as_slice());
    let astray = (&effect * &step - &shift).norm();
    (astray <= ASTRAY * shift.norm()).then(|| (drives.effect() * step).iter().copied().collect())
}

/// How the tip moves with each joint. Joints with no motor have no effect.
pub(crate) fn tip_by_joint(
    mechanism: &Mechanism,
    tip: &Tip,
    place: &Point3<f64>,
    positions: &[f64],
) -> Option<DMatrix<f64>> {
    if !passive_joints(mechanism).is_empty() {
        return Some(through_loops(mechanism, tip, positions));
    }
    let poses = link_poses(mechanism, positions).ok()?;
    let mut carriers = vec![false; mechanism.links.len()];
    let mut link = tip.link;
    carriers[link.0] = true;
    while let Some(joint) = mechanism.joints.iter().find(|joint| joint.child == link) {
        link = joint.parent;
        carriers[link.0] = true;
    }
    let mut effect = DMatrix::zeros(3, mechanism.joints.len());
    for (index, joint) in mechanism.joints.iter().enumerate() {
        let driven = mechanism.actuation.terms.iter().any(|t| t.joint.0 == index);
        if !carriers[joint.child.0] || !driven {
            continue;
        }
        let frame = poses[joint.child.0];
        let axis = frame * joint.axis.value.normalize();
        let column: Vector3<f64> = match joint.kind.value {
            JointKind::Rotating => axis.cross(&(place - Point3::from(frame.translation.vector))),
            JointKind::Sliding => axis,
            JointKind::Fixed => Vector3::zeros(),
        };
        effect.set_column(index, &column);
    }
    Some(effect)
}

/// Where a loop closes, a motor moves the tip also through the passive joints, so
/// the effect is measured by moving each driven joint a little.
fn through_loops(mechanism: &Mechanism, tip: &Tip, positions: &[f64]) -> DMatrix<f64> {
    const LITTLE: f64 = 1e-5;
    let mut effect = DMatrix::zeros(3, mechanism.joints.len());
    let passive = passive_joints(mechanism);
    for index in 0..mechanism.joints.len() {
        let driven = mechanism.actuation.terms.iter().any(|t| t.joint.0 == index);
        if !driven || passive.contains(&index) {
            continue;
        }
        let at = |change: f64| {
            let mut pose = solve_passive(mechanism, positions);
            pose[index] += change;
            tip.place(mechanism, &pose)
        };
        if let (Some(ahead), Some(behind)) = (at(LITTLE), at(-LITTLE)) {
            effect.set_column(index, &((ahead - behind) / (2.0 * LITTLE)));
        }
    }
    effect
}
