//! Lays the answers of two cameras on each other, for a machine with several branches.
//!
//! What goes in: the answers that two cameras learned alone, each in its own frame. What comes
//! out: the size of each branch (for example a finger) in both answers, and the place that
//! moves the second answer onto the first. Nothing in the pictures of one camera ties the
//! branches together: each one can be larger and farther away on its own, and the pictures stay
//! the same. So every branch gets its own size in each answer. One camera can also take a
//! branch for its mirror image. The axes of such a branch disagree, and it must not turn the
//! others.

use crate::{Fit, Screw, align::turn_between};
use nalgebra::{DMatrix, DVector, Isometry3, Matrix3, Rotation3, Translation3, Vector3};
use std::collections::BTreeMap;

/// The axis of one joint in the first and in the other answer, each with its movement for each
/// unit of motor movement.
type Pair = [(Screw, f64); 2];

/// A branch whose axes differ by more than this on average (radians, 14 degrees) is a mirror
/// image in one of the answers.
const OTHER_IMAGE: f64 = 0.25;

/// How one answer lies on the other.
struct Laid {
    /// Moves the other answer onto the first, after the sizes were applied.
    place: Isometry3<f64>,
    /// For each branch, the size factors of the first and of the other answer.
    sizes: Vec<[f64; 2]>,
}

/// Gives the branches in both answers sizes that agree, and returns the place that moves the
/// other answer onto the first. `both` holds the joints that both know. With `is_fixed` the
/// first answer keeps its sizes. With `by`, a joint on the base, only the branch of that joint
/// counts, for when the others may be wrong. `None` for a machine with one branch or with
/// closed rings, or when no sizes fit.
pub(crate) fn lay_branches(
    first: &mut Fit,
    other: &mut Fit,
    both: &[usize],
    is_fixed: bool,
    by: Option<usize>,
) -> Option<Isometry3<f64>> {
    let base = |fit: &Fit, joint: usize| fit.structure.chain(joint)[0];
    let mut branches: BTreeMap<usize, Vec<Pair>> = BTreeMap::new();
    for &joint in both {
        // The answers can disagree on what carries a joint.
        if base(first, joint) == base(other, joint) {
            let pair = [&*first, &*other].map(|fit| (fit.screws[joint], fit.ratios[joint]));
            branches.entry(base(first, joint)).or_default().push(pair);
        }
    }
    let has_loops = [&*first, &*other].iter().any(|fit| !fit.pins.is_empty());
    if branches.len() < 2 || has_loops {
        return None;
    }
    let (bases, pairs): (Vec<usize>, Vec<Vec<Pair>>) = branches.into_iter().unzip();
    let by = match by {
        Some(joint) => Some(bases.iter().position(|&base| base == joint)?),
        None => None,
    };
    let laid = lay(&pairs, is_fixed, by)?;
    let middle = |side: usize| {
        let sum: f64 = laid.sizes.iter().map(|sizes| sizes[side]).sum();
        sum / laid.sizes.len() as f64
    };
    for (side, fit) in [first, other].into_iter().enumerate() {
        let known: BTreeMap<usize, f64> = bases
            .iter()
            .zip(&laid.sizes)
            .map(|(base, sizes)| (*base, sizes[side]))
            .collect();
        let size_of = |joint: usize, fit: &Fit| {
            let own = known.get(&base(fit, joint)).copied();
            own.unwrap_or_else(|| middle(side))
        };
        resize(fit, size_of);
    }
    Some(laid.place)
}

/// Finds the turn, the shift and the sizes for the branches. Branches that do not agree with
/// the turn do not count for the shift. `None` when the sizes have no sensible answer.
fn lay(branches: &[Vec<Pair>], is_fixed: bool, by: Option<usize>) -> Option<Laid> {
    let turn = by.map_or_else(|| best_turn(branches), |branch| turn_of(&branches[branch]));
    let mut agree: Vec<usize> = (0..branches.len())
        .filter(|&branch| miss(&branches[branch], &turn) < OTHER_IMAGE)
        .collect();
    if let Some(branch) = by {
        agree = vec![branch];
    } else if agree.is_empty() {
        agree = (0..branches.len()).collect();
    }
    let sure: Vec<&Vec<Pair>> = agree.iter().map(|&branch| &branches[branch]).collect();
    let (shift, found) = sizes_and_shift(&sure, &turn, is_fixed)?;
    // The base holds the branches near each other, so a branch that does not agree gets the
    // mean size of the others.
    let middle = [0, 1].map(|side| found.iter().map(|s| s[side]).sum::<f64>() / found.len() as f64);
    let size_of = |branch: usize| match agree.iter().position(|&b| b == branch) {
        Some(index) => found[index],
        None => middle,
    };
    Some(Laid {
        place: Isometry3::from_parts(Translation3::from(shift), turn.into()),
        sizes: (0..branches.len()).map(size_of).collect(),
    })
}

/// Returns the turn on which the most branches agree. The turn from each branch alone is tried,
/// and the one from all branches together.
fn best_turn(branches: &[Vec<Pair>]) -> Rotation3<f64> {
    let all: Vec<Pair> = branches.iter().flatten().copied().collect();
    let cost = |turn: &Rotation3<f64>| -> f64 {
        let each = branches.iter().map(|branch| miss(branch, turn));
        each.map(|angle| angle.min(OTHER_IMAGE).powi(2)).sum()
    };
    let alone = branches.iter().filter(|branch| branch.len() > 1);
    alone
        .map(|branch| turn_of(branch))
        .chain([turn_of(&all)])
        .min_by(|a, b| cost(a).total_cmp(&cost(b)))
        .expect("there is the turn of all branches")
}

/// Returns the turn that lays the axes of the other answer on those of the first.
fn turn_of(pairs: &[Pair]) -> Rotation3<f64> {
    let [first, other] = [0, 1].map(|side| {
        let axes = pairs.iter().map(|pair| pair[side].0.direction);
        axes.collect::<Vec<_>>()
    });
    turn_between(&other, &first)
}

/// Returns the mean angle in radians between the axes of a branch in both answers, after the
/// turn.
fn miss(branch: &[Pair], turn: &Rotation3<f64>) -> f64 {
    let angles = branch.iter().map(|[(first, _), (other, _)]| {
        let turned = turn * other.direction.into_inner();
        turned.angle(&first.direction.into_inner())
    });
    angles.sum::<f64>() / branch.len() as f64
}

/// Returns the linear equations that one joint gives, without the part along the axis, because
/// any place on the axis is as good:
///
/// ```text
/// other * its size + shift - first * its size = 0
/// ```
///
/// A sliding joint has no place, but it must go equally far in both answers.
fn rule([(first, goal), (other, travel)]: &Pair, turn: &Rotation3<f64>) -> Matrix3x5 {
    let mut rows = Matrix3x5::zeros();
    if first.slides() {
        rows[(0, 0)] = -goal;
        rows[(0, 1)] = *travel;
        return rows;
    }
    let direction = first.direction.into_inner();
    let off_line = Matrix3::identity() - direction * direction.transpose();
    rows.set_column(0, &-(off_line * first.through.coords));
    rows.set_column(1, &(off_line * (turn * other.through.coords)));
    rows.fixed_view_mut::<3, 3>(0, 2).copy_from(&off_line);
    rows
}

/// Three equations with five unknowns: the size of the first answer, the size of the other one,
/// and the three numbers of the shift.
type Matrix3x5 = nalgebra::SMatrix<f64, 3, 5>;

/// Solves the equations of all branches together for the shift and the sizes. The first branch
/// of the first answer keeps its size, because the size of the whole machine is free. `None`
/// when a size would not be positive.
fn sizes_and_shift(
    branches: &[&Vec<Pair>],
    turn: &Rotation3<f64>,
    is_fixed: bool,
) -> Option<(Vector3<f64>, Vec<[f64; 2]>)> {
    let count = branches.len();
    let joints: usize = branches.iter().map(|branch| branch.len()).sum();
    let mut system = DMatrix::zeros(3 * joints, 3 + 2 * count);
    let mut target = DVector::zeros(3 * joints);
    let mut row = 0;
    for (index, branch) in branches.iter().enumerate() {
        for pair in branch.iter() {
            let rule = rule(pair, turn);
            system
                .fixed_view_mut::<3, 3>(row, 0)
                .copy_from(&rule.fixed_columns::<3>(2));
            system
                .fixed_view_mut::<3, 1>(row, 3 + index)
                .copy_from(&rule.column(1));
            if is_fixed || index == 0 {
                target.fixed_rows_mut::<3>(row).copy_from(&-rule.column(0));
            } else {
                system
                    .fixed_view_mut::<3, 1>(row, 3 + count + index)
                    .copy_from(&rule.column(0));
            }
            row += 3;
        }
    }
    let answer = system.svd(true, true).solve(&target, 1e-9).ok()?;
    let size = |index: usize| {
        let is_kept = is_fixed || index == 0;
        let first = if is_kept {
            1.0
        } else {
            answer[3 + count + index]
        };
        [first, answer[3 + index]]
    };
    let sizes: Vec<[f64; 2]> = (0..count).map(size).collect();
    let shift = Vector3::new(answer[0], answer[1], answer[2]);
    sizes
        .iter()
        .flatten()
        .all(|size| *size > 0.0)
        .then_some((shift, sizes))
}

/// Makes each branch larger or smaller about the camera, which does not change the pictures of
/// that camera. `size_of` gives the factor for each joint.
fn resize(fit: &mut Fit, size_of: impl Fn(usize, &Fit) -> f64) {
    let sizes: Vec<f64> = (0..fit.screws.len())
        .map(|joint| size_of(joint, fit))
        .collect();
    for (joint, size) in sizes.iter().enumerate() {
        fit.screws[joint].through *= *size;
        if fit.screws[joint].slides() {
            fit.ratios[joint] *= size;
        }
    }
    let links = fit.structure.link_of_track.iter();
    for (point, link) in fit.points.iter_mut().zip(links) {
        if let (Some(point), Some(link)) = (point, link) {
            *point *= sizes[*link];
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mechanism::JointKind;
    use nalgebra::{Point3, Unit};

    /// Three branches of three joints each, as the first camera has them.
    fn hand() -> Vec<Vec<(Screw, f64)>> {
        let line = |d: [f64; 3], p: [f64; 3]| Screw {
            kind: JointKind::Rotating,
            direction: Unit::new_normalize(Vector3::from(d)),
            through: Point3::from(p),
        };
        let finger = |at: f64| {
            vec![
                (line([0.1, 0.9, 0.2], [at, 0.1, 1.0]), 1.0),
                (line([1.0, 0.1 * at, 0.3], [at, 0.0, 1.1]), 1.0),
                (line([1.0, 0.1 * at, 0.3], [at, -0.2, 1.0 + at]), 1.0),
            ]
        };
        [-0.2, 0.05, 0.3].map(finger).to_vec()
    }

    fn place() -> Isometry3<f64> {
        Isometry3::new(Vector3::new(0.8, -0.1, 0.4), Vector3::new(0.1, -0.9, 0.2))
    }

    /// The same machine as the other camera has it, each branch in its own size.
    fn pairs(sizes: [[f64; 2]; 3]) -> Vec<Vec<Pair>> {
        let branch = |(finger, [first, other]): (Vec<(Screw, f64)>, [f64; 2])| {
            let pair = |(screw, ratio): (Screw, f64)| {
                let back = place().inverse();
                let theirs = Screw {
                    direction: back * screw.direction,
                    through: (back * screw.through) / other,
                    ..screw
                };
                let ours = Screw {
                    through: screw.through / first,
                    ..screw
                };
                [(ours, ratio), (theirs, ratio)]
            };
            finger.into_iter().map(pair).collect()
        };
        hand().into_iter().zip(sizes).map(branch).collect()
    }

    #[test]
    fn every_branch_finds_its_own_size() {
        let sizes = [[1.0, 1.4], [0.7, 0.9], [1.6, 2.0]];
        let laid = lay(&pairs(sizes), false, None).unwrap();
        assert!((laid.place.inverse() * place()).translation.vector.norm() < 1e-9);
        for (found, real) in laid.sizes.iter().zip(sizes) {
            assert!((0..2).all(|side| (found[side] - real[side]).abs() < 1e-9));
        }
    }

    #[test]
    fn a_mirrored_branch_does_not_turn_the_others() {
        let mut pairs = pairs([[1.0, 1.4], [0.7, 0.9], [1.6, 2.0]]);
        for [_, (other, _)] in &mut pairs[1] {
            let [x, y, z] = other.direction.into_inner().into();
            other.direction = Unit::new_normalize(Vector3::new(-x, -y, z));
        }
        let laid = lay(&pairs, false, None).unwrap();
        assert!((laid.place.inverse() * place()).translation.vector.norm() < 1e-9);
        let turn = best_turn(&pairs).into_inner();
        let real = place().rotation.to_rotation_matrix().into_inner();
        assert!((turn - real).norm() < 1e-9);
    }
}
