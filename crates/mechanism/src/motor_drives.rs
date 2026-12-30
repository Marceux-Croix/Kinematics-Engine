//! What the motors can do together. A "drive" is one independent way the machine can
//! move. Motors that move the same joints in a fixed proportion are one drive, so a joint
//! target never pulls them apart. A motor that moves no joint is in no drive, and gets no
//! goal.

use crate::{Mechanism, MotorAddress, passive_joints};
use nalgebra::{DMatrix, DVector};

/// One freedom of the machine. A step of 1 moves each motor and each joint by its
/// number here. For a single motor, a step is a turn of that motor in radians.
#[derive(Clone, Debug, PartialEq)]
pub struct MotorDrive {
    /// Each motor of the drive, with how far it moves for one step.
    pub motors: Vec<(MotorAddress, f64)>,
    /// Each joint that moves, by index, with how far it moves for one step.
    pub joints: Vec<(usize, f64)>,
}

/// All drives of one machine, ready to turn wanted joint movements into motor movements.
#[derive(Clone, Debug)]
pub struct MotorDrives {
    all: Vec<MotorDrive>,
    /// Joint movement for each step of each drive.
    effect: DMatrix<f64>,
    passive: Vec<usize>,
}

/// The column of the first motor of a drive, and each motor's size along it.
type Group<'a> = (DVector<f64>, Vec<(&'a MotorAddress, f64)>);

/// Columns that point this nearly the same way are moved as one.
const SAME_WAY: f64 = 1e-6;

impl MotorDrives {
    /// Groups the motors of `model` into drives.
    pub fn of(model: &Mechanism) -> Self {
        let joints = model.joints.len();
        let mut motors: Vec<(&MotorAddress, DVector<f64>)> = vec![];
        for term in &model.actuation.terms {
            let at = motors.iter().position(|(name, _)| **name == term.motor);
            let at = at.unwrap_or_else(|| {
                motors.push((&term.motor, DVector::zeros(joints)));
                motors.len() - 1
            });
            if let Some(ratio) = motors[at].1.get_mut(term.joint.0) {
                *ratio += term.ratio;
            }
        }
        let mut groups: Vec<Group> = vec![];
        for (name, column) in motors {
            if column.norm() == 0.0 {
                continue;
            }
            let same = groups.iter_mut().find(|(first, _)| {
                let cosine = first.dot(&column) / (first.norm() * column.norm());
                cosine.abs() > 1.0 - SAME_WAY
            });
            match same {
                Some((first, members)) => {
                    members.push((name, first.dot(&column) / first.norm_squared()));
                }
                None => groups.push((column, vec![(name, 1.0)])),
            }
        }
        let mut effect = DMatrix::zeros(joints, groups.len());
        let all = groups.into_iter().enumerate().map(|(number, group)| {
            let (column, members) = group;
            effect.set_column(number, &column);
            let count = members.len() as f64;
            MotorDrive {
                motors: members
                    .into_iter()
                    .map(|(name, size)| (name.clone(), 1.0 / (count * size)))
                    .collect(),
                joints: column
                    .iter()
                    .copied()
                    .enumerate()
                    .filter(|(_, ratio)| *ratio != 0.0)
                    .collect(),
            }
        });
        Self {
            all: all.collect(),
            effect,
            passive: passive_joints(model),
        }
    }

    /// Returns all drives, in the column order of `effect`.
    pub fn all(&self) -> &[MotorDrive] {
        &self.all
    }

    /// Joint movement (rows) for each step of each drive (columns).
    pub fn effect(&self) -> &DMatrix<f64> {
        &self.effect
    }

    /// The steps that move the named joints by these amounts, as nearly as the
    /// drives can. A drive that moves none of them takes no step.
    pub fn steps(&self, wanted: &[(usize, f64)]) -> Vec<f64> {
        let drives = self.all.len();
        if wanted.is_empty() || drives == 0 {
            return vec![0.0; drives];
        }
        let rows = DMatrix::from_fn(wanted.len(), drives, |row, drive| {
            self.effect[(wanted[row].0, drive)]
        });
        let change = DVector::from_iterator(wanted.len(), wanted.iter().map(|w| w.1));
        let svd = rows.svd(true, true);
        let least = 1e-9 * svd.singular_values.max();
        match svd.solve(&change, least) {
            Ok(steps) => steps.iter().copied().collect(),
            Err(_) => vec![0.0; drives],
        }
    }

    /// The pose nearest to the wanted positions of the named joints that the drives
    /// can reach from `from`. Joints that the same motors move go along.
    pub fn reach(&self, from: &[f64], wanted: &[(usize, f64)]) -> Vec<f64> {
        let changes: Vec<_> = wanted
            .iter()
            .map(|&(joint, position)| (joint, position - from[joint]))
            .collect();
        let steps = DVector::from_vec(self.steps(&changes));
        let moved = &self.effect * steps;
        let mut pose: Vec<f64> = from.iter().zip(moved.iter()).map(|(f, m)| f + m).collect();
        // A wanted place that the drives can reach is given exactly.
        for &(joint, position) in wanted {
            if (pose[joint] - position).abs() < 1e-9 {
                pose[joint] = position;
            }
        }
        pose
    }

    /// The pose nearest to `pose` that the drives can reach from `from`. Passive
    /// joints of closed loops are taken as `pose` has them.
    pub fn possible(&self, from: &[f64], pose: &[f64]) -> Vec<f64> {
        let mut start = from.to_vec();
        for &joint in &self.passive {
            start[joint] = pose[joint];
        }
        let driven = |joint: &usize| self.is_driven(*joint) && !self.passive.contains(joint);
        let wanted: Vec<_> = (0..pose.len())
            .filter(driven)
            .map(|joint| (joint, pose[joint]))
            .collect();
        self.reach(&start, &wanted)
    }

    /// Returns whether any motor moves this joint.
    pub fn is_driven(&self, joint: usize) -> bool {
        self.all
            .iter()
            .any(|drive| drive.joints.iter().any(|j| j.0 == joint))
    }

    /// The joints that move when `joint` moves, itself included.
    pub fn coupled(&self, joint: usize) -> Vec<usize> {
        let mut together = vec![joint];
        for drive in &self.all {
            if drive.joints.iter().any(|j| j.0 == joint) {
                together.extend(drive.joints.iter().map(|j| j.0));
            }
        }
        together.sort_unstable();
        together.dedup();
        together
    }

    /// How far each motor goes when the joints move by `change`.
    pub fn motor_changes(&self, change: &[(usize, f64)]) -> Vec<(&MotorAddress, f64)> {
        let steps = self.steps(change);
        let drives = self.all.iter().zip(steps).enumerate();
        let moved = |number: usize| {
            change
                .iter()
                .any(|&(joint, _)| self.effect[(joint, number)] != 0.0)
        };
        drives
            .filter(|(number, _)| moved(*number))
            .flat_map(|(_, (drive, step))| {
                drive
                    .motors
                    .iter()
                    .map(move |(name, way)| (name, way * step))
            })
            .collect()
    }

    /// Where each motor must go to bring the named joints to their positions.
    /// `joints` and `motor` are the positions now.
    pub fn motor_goals(
        &self,
        wanted: &[(usize, f64)],
        joints: &[f64],
        motor: impl Fn(&MotorAddress) -> Option<f64>,
    ) -> Vec<(MotorAddress, f64)> {
        let changes: Vec<_> = wanted
            .iter()
            .map(|&(joint, position)| (joint, position - joints[joint]))
            .collect();
        let moves = self.motor_changes(&changes).into_iter();
        moves
            .filter_map(|(name, way)| Some((name.clone(), motor(name)? + way)))
            .collect()
    }

    /// Returns the largest movement of any motor when the driven joints move by `change`
    /// (one entry per joint).
    pub fn motor_span(&self, change: &[f64]) -> f64 {
        let driven: Vec<_> = change
            .iter()
            .copied()
            .enumerate()
            .filter(|(joint, _)| self.is_driven(*joint))
            .collect();
        let motors = self.motor_changes(&driven);
        motors
            .iter()
            .fold(0.0, |most, (_, way)| most.max(way.abs()))
    }

    /// Motor movement for each unit of movement of this joint: the number that turns
    /// a limit in motor radians into a limit in joint units. 1 without a motor.
    pub fn motor_per_unit(&self, joint: usize) -> f64 {
        let motors = self.motor_changes(&[(joint, 1.0)]);
        let most = motors
            .iter()
            .fold(0.0_f64, |most, (_, way)| most.max(way.abs()));
        if most > 0.0 { most } else { 1.0 }
    }

    /// Returns `motor_per_unit` of every joint, in joint order.
    pub fn per_joint(&self) -> Vec<f64> {
        (0..self.effect.nrows())
            .map(|joint| self.motor_per_unit(joint))
            .collect()
    }

    /// Adds one step of each drive to the joint positions. A step is shortened so that
    /// its drive takes no joint out of its range (`[low, high]` for each joint).
    pub fn step_within(&self, positions: &mut [f64], steps: &[f64], ranges: &[[f64; 2]]) {
        for (drive, step) in self.all.iter().zip(steps) {
            let (mut low, mut high) = (f64::NEG_INFINITY, f64::INFINITY);
            for &(joint, ratio) in &drive.joints {
                let ends = ranges[joint].map(|end| (end - positions[joint]) / ratio);
                low = low.max(ends[0].min(ends[1]));
                high = high.min(ends[0].max(ends[1]));
            }
            let step = step.min(high).max(low);
            for &(joint, ratio) in &drive.joints {
                positions[joint] += ratio * step;
            }
        }
    }
}
