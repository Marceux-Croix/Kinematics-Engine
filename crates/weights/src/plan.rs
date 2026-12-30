//! Where the machine stands for the measurement of each joint.
//!
//! Only one joint moves during a measurement. The others stand where that joint lifts its
//! part the most, which also tilts a joint that spins a part about its own length. Among such
//! positions, the set is taken whose smallest singular value is the largest, so that the
//! unknowns are told apart as well as the joint can.

use crate::{Error, Gravity, Up, segments::order};
use nalgebra::{DMatrix, DVector};
use rand::{RngExt, SeedableRng, rngs::StdRng};

/// What the caller decides about the positions.
#[derive(Clone, Debug)]
pub struct PlanSettings {
    /// Lowest and highest position of each joint of the model.
    pub ranges: Vec<[f64; 2]>,
    /// How far a motor turns on each side of a position to measure it, in radians.
    pub arc: f64,
    /// Positions for each joint.
    pub positions: usize,
    /// Random positions that are tried for each joint.
    pub candidates: usize,
    pub seed: u64,
}

impl PlanSettings {
    /// The ranges of the model, 12 positions for each joint and an arc of 0.2 radians.
    pub fn new(ranges: Vec<[f64; 2]>) -> Self {
        Self {
            ranges,
            arc: 0.2,
            positions: 12,
            candidates: 600,
            seed: 0,
        }
    }
}

/// The positions for one joint.
#[derive(Clone, Debug, PartialEq)]
pub struct JointPlan {
    /// The motor that moves, as its number in `Mechanism::actuators`.
    pub motor: usize,
    /// Positions of all motors, in radians.
    pub positions: Vec<Vec<f64>>,
    /// Why the joint cannot be measured, when `positions` is empty.
    pub skipped: Option<String>,
}

/// The plan, the farthest joint first.
#[derive(Clone, Debug, PartialEq)]
pub struct Plan {
    pub joints: Vec<JointPlan>,
}

/// Least lift for a joint to be measured: what a slope of 5 degrees gives.
const LEAST_LIFT: f64 = 0.087;
/// The arc of a measurement is checked at poses this far apart, in radians.
const ARC_STEP: f64 = 0.05;
/// Random sets of positions that are compared.
const SETS: usize = 300;

/// Makes the plan. `allowed` says whether the machine may stand at these joint positions.
pub fn plan(
    gravity: &Gravity,
    up: Up,
    settings: &PlanSettings,
    allowed: &dyn Fn(&[f64]) -> bool,
) -> Result<Plan, Error> {
    let mechanism = gravity.mechanism();
    if settings.ranges.len() != mechanism.joints.len() {
        return Err(Error::Mismatch);
    }
    let kinematics = Kinematics::new(gravity);
    let mut rng = StdRng::seed_from_u64(settings.seed);
    let mut joints = vec![];
    for (motor, _) in order(gravity) {
        let mut candidates = vec![];
        for _ in 0..settings.candidates {
            let wanted: Vec<f64> = settings
                .ranges
                .iter()
                .map(|r| r[0] + (r[1] - r[0]) * rng.random::<f64>())
                .collect();
            let motors = kinematics.motors(&wanted);
            let steps = (settings.arc / ARC_STEP).ceil() as i32;
            let mut arc = (-steps..=steps).map(|i| settings.arc * f64::from(i) / f64::from(steps));
            let fits = arc.all(|step| {
                let mut at = motors.clone();
                at[motor] += step;
                let q = kinematics.joints(&at);
                let inside = q.iter().zip(&settings.ranges);
                inside
                    .into_iter()
                    .all(|(q, r)| *q >= r[0] - 1e-9 && *q <= r[1] + 1e-9)
                    && allowed(&q)
            });
            if !fits {
                continue;
            }
            let q = kinematics.joints(&motors);
            let row = gravity.regressor(&q, up.direction)?.row(motor).transpose();
            candidates.push((motors, row));
        }
        let lift = |row: &DVector<f64>| row.norm();
        candidates.sort_by(|a, b| lift(&b.1).partial_cmp(&lift(&a.1)).expect("numbers"));
        let best = candidates
            .first()
            .map_or(0.0, |c| level(gravity, motor, &c.1));
        if best < LEAST_LIFT {
            let why = if candidates.is_empty() {
                "no allowed position leaves room to move this joint"
            } else {
                "this joint lifts nothing: its axis stays upright, or it slides level"
            };
            joints.push(JointPlan {
                motor,
                positions: vec![],
                skipped: Some(why.into()),
            });
            continue;
        }
        let strong = 0.6 * lift(&candidates[0].1);
        let keep = candidates
            .iter()
            .take_while(|c| lift(&c.1) >= strong)
            .count();
        candidates.truncate(keep.max(2 * settings.positions).min(candidates.len()));
        let positions = pick(&candidates, settings.positions, &mut rng);
        joints.push(JointPlan {
            motor,
            positions,
            skipped: None,
        });
    }
    Ok(Plan { joints })
}

/// How level the axis can stand: the lift by a mass one meter off the axis, over the lift
/// when the axis is level.
fn level(gravity: &Gravity, motor: usize, row: &DVector<f64>) -> f64 {
    let full = gravity
        .joints_of(motor)
        .iter()
        .map(|j| j.1.abs())
        .sum::<f64>()
        * crate::gravity::GRAVITY;
    let slides = gravity.joints_of(motor).iter().all(|&(joint, _)| {
        gravity.mechanism().joints[joint].kind.value == mechanism::JointKind::Sliding
    });
    let columns = 0..gravity.links().len();
    let lift = columns.map(|c| {
        if slides {
            row[4 * c].abs() / gravity.meters()
        } else {
            row.rows(4 * c + 1, 3).norm()
        }
    });
    lift.fold(0.0, f64::max) / full
}

/// The set of `count` candidates whose smallest singular value that carries information is
/// the largest, of many random sets.
fn pick(candidates: &[(Vec<f64>, DVector<f64>)], count: usize, rng: &mut StdRng) -> Vec<Vec<f64>> {
    let count = count.min(candidates.len());
    let table = |chosen: &[usize]| {
        DMatrix::from_fn(chosen.len(), candidates[0].1.len(), |i, j| {
            candidates[chosen[i]].1[j]
        })
    };
    let all: Vec<usize> = (0..candidates.len()).collect();
    let svd = table(&all).svd(false, true);
    let most = svd.singular_values.max();
    let right = svd.v_t.expect("asked for");
    let told: Vec<_> = (0..svd.singular_values.len())
        .filter(|&i| svd.singular_values[i] > 1e-6 * most)
        .map(|i| right.row(i).transpose())
        .collect();
    let basis = DMatrix::from_columns(&told);
    let smallest = |chosen: &[usize]| {
        let values = (table(chosen) * &basis).singular_values();
        let rank = chosen.len().min(basis.ncols());
        let mut sorted: Vec<f64> = values.iter().copied().collect();
        sorted.sort_by(|a, b| b.partial_cmp(a).expect("numbers"));
        sorted[rank - 1]
    };
    let mut best: (f64, Vec<usize>) = (-1.0, vec![]);
    for _ in 0..SETS {
        let mut chosen = all.clone();
        for i in 0..count {
            let other = rng.random_range(i..chosen.len());
            chosen.swap(i, other);
        }
        chosen.truncate(count);
        let score = smallest(&chosen);
        if score > best.0 {
            best = (score, chosen);
        }
    }
    best.1.iter().map(|&i| candidates[i].0.clone()).collect()
}

/// Joint positions from motor positions and the other way around.
pub(crate) struct Kinematics {
    effect: DMatrix<f64>,
    back: DMatrix<f64>,
    offsets: DVector<f64>,
}

impl Kinematics {
    pub fn new(gravity: &Gravity) -> Self {
        let mechanism = gravity.mechanism();
        let mut effect = DMatrix::zeros(mechanism.joints.len(), gravity.motors());
        for motor in 0..gravity.motors() {
            for (joint, ratio) in gravity.joints_of(motor) {
                effect[(joint, motor)] += ratio;
            }
        }
        let back = effect
            .clone()
            .pseudo_inverse(1e-9)
            .expect("the limit is not negative");
        let offsets = DVector::from_fn(mechanism.joints.len(), |j, _| {
            let offsets = &mechanism.actuation.joint_offsets;
            offsets.get(&mechanism::JointId(j)).copied().unwrap_or(0.0)
        });
        Self {
            effect,
            back,
            offsets,
        }
    }

    pub fn joints(&self, motors: &[f64]) -> Vec<f64> {
        let moved = &self.effect * DVector::from_column_slice(motors);
        (moved + &self.offsets).iter().copied().collect()
    }

    pub fn motors(&self, joints: &[f64]) -> Vec<f64> {
        let wanted = DVector::from_column_slice(joints) - &self.offsets;
        (&self.back * wanted).iter().copied().collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::Vector3;
    use sim::desktop_arm;

    #[test]
    fn skips_the_upright_joint_and_keeps_to_the_allowed_positions() {
        let mechanism = desktop_arm().mechanism;
        let gravity = Gravity::new(&mechanism).unwrap();
        let ranges = mechanism.joints.iter().map(|j| j.range.value).collect();
        let settings = PlanSettings::new(ranges);
        let up = Up {
            direction: Vector3::z(),
            deviation: 0.0,
        };
        let allowed = |q: &[f64]| q[1] > 0.0;
        let plan = plan(&gravity, up, &settings, &allowed).unwrap();
        // Motor 0 turns about the vertical.
        let base = plan.joints.last().unwrap();
        assert_eq!(base.motor, 0);
        assert!(base.skipped.is_some() && base.positions.is_empty());
        let kinematics = Kinematics::new(&gravity);
        for joint in &plan.joints[..5] {
            assert_eq!(joint.positions.len(), 12, "motor {}", joint.motor);
            for motors in &joint.positions {
                let q = kinematics.joints(motors);
                assert!(allowed(&q));
                // Each joint is tilted until its axis is far from upright, also the last
                // one, which spins its part about its own length.
                let carried = mechanism.joints[joint.motor].child;
                let pose = mechanism::link_poses(&mechanism, &q).unwrap()[carried.0];
                let axis = pose * mechanism.joints[joint.motor].axis.value;
                assert!(axis.z.abs() < 0.8, "motor {}: {axis}", joint.motor);
            }
        }
    }
}
