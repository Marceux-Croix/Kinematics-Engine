//! Inverse kinematics for several tips (far ends of the machine) at once, by damped
//! least squares (repeated small corrections, held back a little so that they stay
//! stable). Joints that carry more than one of them are solved for all of them together.

use crate::{
    Tip,
    reach::{Motors, tip_by_joint},
};
use mechanism::{Mechanism, solve_passive};
use nalgebra::{DMatrix, DVector, Point3};
use rand::{RngExt, SeedableRng, rngs::StdRng};

/// Result of a search for several tips.
#[derive(Clone, Debug)]
pub struct ReachedMany {
    pub positions: Vec<f64>,
    /// Distance that remains between each tip and its point.
    pub misses: Vec<f64>,
}

impl ReachedMany {
    /// Returns the largest of the distances that remain.
    pub fn worst(&self) -> f64 {
        self.misses.iter().copied().fold(0.0, f64::max)
    }

    /// Returns the sum of the distances that remain.
    fn total(&self) -> f64 {
        self.misses.iter().sum()
    }
}

/// Most corrections in one search.
const STEPS: usize = 60;
/// Largest change of one motor in one step.
const LARGEST: f64 = 0.25;
/// Other starts to try when the present pose leads nowhere.
const OTHER_STARTS: usize = 60;
/// A step must shrink the miss by this share, or the search is stuck.
const SLOW: f64 = 0.999;
/// Number of steps without progress after which a search stops.
const PATIENCE: usize = 8;

/// Moves only joints that carry one of the tips. Starts at the present pose, and
/// then at others, until every tip is within `near` of its point and `accept`
/// allows the pose. Otherwise the answer is the nearest that the search found, an
/// allowed one before one that is not, so check `misses`.
pub fn reach_points(
    mechanism: &Mechanism,
    targets: &[(Tip, Point3<f64>)],
    present: &[f64],
    near: f64,
    accept: impl Fn(&[f64]) -> bool,
) -> Option<ReachedMany> {
    let carried: Vec<Vec<bool>> = targets
        .iter()
        .map(|(tip, _)| carriers(mechanism, tip))
        .collect();
    // The same input always gives the same answer.
    let mut random = StdRng::seed_from_u64(11);
    let motors = Motors::of(mechanism);
    let mut start = present.to_vec();
    let mut best: Option<(bool, ReachedMany)> = None;
    for attempt in 0..=OTHER_STARTS {
        let found = search(mechanism, &motors, targets, &start, near)?;
        let arrived = found.worst() <= near;
        let allowed = accept(&found.positions);
        // Allowed poses rank first, then the number of tips that arrived, then the total
        // miss. So a tip that cannot get there does not spoil the others.
        let rank = |allowed: bool, reached: &ReachedMany| {
            let there = reached.misses.iter().filter(|miss| **miss <= near).count();
            (allowed, there, -reached.total())
        };
        let better = best
            .as_ref()
            .is_none_or(|(was_allowed, old)| rank(allowed, &found) > rank(*was_allowed, old));
        // Tips that arrived keep their joints, unless the pose as a whole is bad.
        start.clone_from(&found.positions);
        let mut again = vec![false; mechanism.joints.len()];
        for (carried, miss) in carried.iter().zip(&found.misses) {
            if *miss > near || !allowed || attempt % 8 == 7 {
                again.iter_mut().zip(carried).for_each(|(a, c)| *a |= c);
            }
        }
        if better {
            best = Some((allowed, found));
        }
        if arrived && allowed {
            break;
        }
        for (index, joint) in mechanism.joints.iter().enumerate() {
            if again[index] {
                let [low, high] = joint.range.value;
                start[index] = low + (high - low) * random.random_range(0.0..=1.0);
            }
        }
        start = motors.make_possible(present, &start);
    }
    best.map(|(_, reached)| reached)
}

/// The joints between a tip and the base.
fn carriers(mechanism: &Mechanism, tip: &Tip) -> Vec<bool> {
    let mut carried = vec![false; mechanism.joints.len()];
    let mut link = tip.link;
    while let Some(index) = mechanism.joints.iter().position(|j| j.child == link) {
        carried[index] = true;
        link = mechanism.joints[index].parent;
    }
    carried
}

/// One search from `start` for all targets together. Returns the pose with the smallest
/// total miss that was seen.
fn search(
    mechanism: &Mechanism,
    motors: &Motors,
    targets: &[(Tip, Point3<f64>)],
    start: &[f64],
    near: f64,
) -> Option<ReachedMany> {
    let joints = mechanism.joints.len();
    let rows = 3 * targets.len();
    let mut positions = start.to_vec();
    let mut best: Option<ReachedMany> = None;
    let mut damping = 1e-2;
    let mut stuck = 0;
    for _ in 0..STEPS {
        let pose = solve_passive(mechanism, &positions);
        let mut error = DVector::zeros(rows);
        let mut effect = DMatrix::zeros(rows, joints);
        let mut misses = vec![];
        for (number, (tip, target)) in targets.iter().enumerate() {
            let place = tip.place(mechanism, &pose)?;
            let off = target - place;
            misses.push(off.norm());
            error.fixed_rows_mut::<3>(3 * number).copy_from(&off);
            let own = tip_by_joint(mechanism, tip, &place, &pose)?;
            effect.rows_mut(3 * number, 3).copy_from(&own);
        }
        let now = ReachedMany {
            positions: pose,
            misses,
        };
        let nearer = |b: &ReachedMany| {
            let pairs = now.misses.iter().zip(&b.misses);
            pairs
                .into_iter()
                .any(|(now, best)| *best > 0.1 * near && *now < SLOW * best)
        };
        let improved = best.as_ref().is_none_or(nearer);
        if best.as_ref().is_none_or(|b| now.total() < b.total()) {
            best = Some(now);
            damping = (damping * 0.5_f64).max(1e-6);
        } else {
            damping = (damping * 4.0).min(1.0);
        }
        stuck = if improved { 0 } else { stuck + 1 };
        // Far finer than asked for, so that the answer keeps well within it.
        if best.as_ref().is_some_and(|b| b.worst() < 0.1 * near) || stuck > PATIENCE {
            break;
        }
        let mut effect = effect * motors.drives.effect();
        // A drive whose joint at its stop is pushed outward takes no part in this step.
        let push = effect.transpose() * &error;
        for (number, drive) in motors.drives.all().iter().enumerate() {
            let outward = drive.joints.iter().any(|&(joint, ratio)| {
                let [low, high] = motors.ranges[joint];
                let way = ratio * push[number];
                (positions[joint] <= low && way < 0.0) || (positions[joint] >= high && way > 0.0)
            });
            if outward {
                effect.column_mut(number).fill(0.0);
            }
        }
        let square = &effect * effect.transpose();
        let scale = square.trace().max(1e-12) / rows as f64;
        let damped = square + DMatrix::identity(rows, rows) * (damping * scale);
        let change = effect.transpose() * damped.cholesky()?.solve(&error);
        motors.step(&mut positions, &change, LARGEST);
    }
    best
}
