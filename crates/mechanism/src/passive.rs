//! Calculates the passive joints of closed loops (joints that no motor drives) from the
//! driven ones.
//!
//! The solver starts at the zero pose, where the model is built closed, and moves the
//! driven joints to the wanted positions in small steps. So the answer depends only on
//! the driven positions, and does not jump to the other way of closing the loop (for
//! example elbow up instead of elbow down).

use crate::{Drive, JointKind, Mechanism, link_poses, loop_errors};
use nalgebra::{DMatrix, DVector};

/// Largest change of a driven joint between two solved poses, in radians or length
/// units.
const STRIDE: f64 = 0.1;
/// Most steps from the zero pose to the wanted positions.
const MOST_STRIDES: usize = 400;
/// Most correction rounds in each step.
const ITERATIONS: usize = 30;
/// Small change of a joint used to measure how it changes the loop errors.
const DIFFERENCE: f64 = 1e-6;

/// The joints that no motor drives and that a loop can move.
pub fn passive_joints(mechanism: &Mechanism) -> Vec<usize> {
    if mechanism.loops.is_empty() {
        return vec![];
    }
    let terms = &mechanism.actuation.terms;
    let free = |(index, joint): (usize, &crate::Joint)| {
        let passive = joint.drive == Drive::Passive
            && joint.kind.value != JointKind::Fixed
            && terms.iter().all(|term| term.joint.0 != index);
        passive.then_some(index)
    };
    mechanism
        .joints
        .iter()
        .enumerate()
        .filter_map(free)
        .collect()
}

/// `positions` with every passive joint set so that the loops close as well as the
/// model lets them. A machine without loops comes back unchanged.
pub fn solve_passive(mechanism: &Mechanism, positions: &[f64]) -> Vec<f64> {
    let free = passive_joints(mechanism);
    let mut solved = positions.to_vec();
    if free.is_empty() || positions.len() != mechanism.joints.len() {
        return solved;
    }
    for &joint in &free {
        solved[joint] = 0.0;
    }
    let driven: Vec<usize> = (0..solved.len()).filter(|j| !free.contains(j)).collect();
    let farthest = driven
        .iter()
        .map(|&j| positions[j].abs())
        .fold(0.0, f64::max);
    let strides = ((farthest / STRIDE).ceil() as usize).clamp(1, MOST_STRIDES);
    let mut before: Vec<f64> = vec![0.0; free.len()];
    for stride in 1..=strides {
        let share = stride as f64 / strides as f64;
        for &joint in &driven {
            solved[joint] = share * positions[joint];
        }
        // Each passive joint starts from a guess that repeats its change in the last step.
        for (&joint, last) in free.iter().zip(&mut before) {
            let here = solved[joint];
            if stride > 1 {
                solved[joint] += here - *last;
            }
            *last = here;
        }
        if close(mechanism, &free, &mut solved).is_none() {
            break;
        }
    }
    solved
}

/// Changes the free joints until the loops close as nearly as possible (damped least
/// squares: repeated small corrections, held back a little so that they stay stable).
/// Returns `None` when the errors cannot be calculated or solved.
fn close(mechanism: &Mechanism, free: &[usize], positions: &mut [f64]) -> Option<()> {
    let errors = |positions: &[f64]| -> Option<DVector<f64>> {
        let poses = link_poses(mechanism, positions).ok()?;
        let all = loop_errors(mechanism, &poses);
        let values = all.iter().flat_map(|error| error.iter().copied());
        Some(DVector::from_vec(values.collect()))
    };
    for _ in 0..ITERATIONS {
        let error = errors(positions)?;
        let mut effect = DMatrix::zeros(error.len(), free.len());
        for (column, &joint) in free.iter().enumerate() {
            let here = positions[joint];
            positions[joint] = here + DIFFERENCE;
            let ahead = errors(positions)?;
            positions[joint] = here - DIFFERENCE;
            let behind = errors(positions)?;
            positions[joint] = here;
            effect.set_column(column, &((ahead - behind) / (2.0 * DIFFERENCE)));
        }
        let mut square = effect.transpose() * &effect;
        let damping = 1e-9 * square.trace().max(1e-12);
        square += DMatrix::identity(free.len(), free.len()) * damping;
        let change = square.cholesky()?.solve(&(effect.transpose() * error));
        for (column, &joint) in free.iter().enumerate() {
            positions[joint] -= change[column];
        }
        if change.amax() < 1e-11 {
            break;
        }
    }
    Some(())
}
