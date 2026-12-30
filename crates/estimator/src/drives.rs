//! Finds which motors drive each joint, before the joints themselves are known.
//!
//! What goes in: the observations. What comes out: a list of joints, each with its motors and
//! their shares, and a note for each motor about which something is not known. Two motors drive
//! the same joint when they move the same points along the same paths. A motor that moves no
//! point, or too few to find an axis, gets a note and no joint. The step is needed because the
//! program does not assume that each motor turns one joint.

use crate::{
    Observations, Track,
    init::FEWEST_POINTS,
    separate::{largest_moves, with_single_moves},
    structure::responses_to,
};
use nalgebra::{Matrix3, Matrix3x2, Vector2, Vector3};

/// A motor and its share in a joint. The movement of the joint is the sum of share times
/// movement over all its motors (before the gear ratio of the fit).
pub type Share = (usize, f64);

/// Two motors with fewer points in common than this may move the same ones by chance.
const FEWEST: usize = 8;
/// More than this many times as many points must follow both motors as follow only one of them.
const CLEARLY: usize = 4;
/// Two paths are the same when they usually differ by less than this many times the noise.
const SAME: f64 = 2.5;
/// Paths shorter than this many times the noise all look the same.
const LONG: f64 = 20.0;
/// Two motors always move together when they never differ by more than this share of their way.
const TOGETHER: f64 = 0.02;

/// The note for a motor that never moved.
pub(crate) const STOOD_STILL: &str = "this motor did not move, so nothing is known about it";
/// The note for a motor that moved no followed point.
pub(crate) const NOTHING_SEEN: &str = "the camera sees nothing move with this motor";
/// The note for a motor that moved too few points to find an axis.
pub(crate) const LITTLE_SEEN: &str = "the camera sees too little move with this motor";
/// The note for motors that never moved apart from each other.
pub(crate) const ALWAYS_TOGETHER: &str =
    "this motor always moved together with another one, so the part of each is not known";

/// The joints that the motors drive, and what is not known.
pub(crate) struct Drives {
    /// For each joint, the motors that drive it with their shares.
    pub joints: Vec<Vec<Share>>,
    /// For each motor, what is not known about it.
    pub notes: Vec<Option<&'static str>>,
}

/// Finds the motors of each joint from the paths of the points. `noise` is the usual tracking
/// error in pixels.
pub(crate) fn find_drives(seen: &Observations, noise: f64) -> Drives {
    let reach = largest_moves(seen);
    let mut notes = vec![None; seen.motor_count()];
    let mut joints: Vec<Vec<Share>> = vec![];
    for motor in 0..seen.motor_count() {
        if reach[motor] == 0.0 {
            notes[motor] = Some(STOOD_STILL);
            continue;
        }
        let partner = joints
            .iter()
            .position(|shares| together(seen, shares[0].0, motor).is_some());
        match partner {
            Some(joint) => {
                let first = joints[joint][0].0;
                let rate = together(seen, first, motor).expect("just found");
                joints[joint].push((motor, 1.0 / rate));
                notes[first] = Some(ALWAYS_TOGETHER);
                notes[motor] = Some(ALWAYS_TOGETHER);
            }
            None => joints.push(vec![(motor, 1.0)]),
        }
    }
    // Motors that always move together get equal shares, so that the sum is the movement of the
    // first one.
    for shares in &mut joints {
        let count = shares.len() as f64;
        shares.iter_mut().for_each(|(_, share)| *share /= count);
    }

    let single = with_single_moves(&as_joints(seen, &joints), noise);
    let moves: Vec<Moves> = (0..joints.len())
        .map(|joint| Moves::new(&single, joint, noise))
        .collect();
    let mut merged: Vec<(usize, Vec<Share>)> = vec![];
    for (joint, shares) in joints.into_iter().enumerate() {
        let moved = moves[joint].responses.iter().filter(|r| **r == Some(true));
        let moved = moved.count();
        if moved < FEWEST_POINTS {
            // A few points can seem to move by chance, so they do not make a joint.
            let note = if moved == 0 {
                NOTHING_SEEN
            } else {
                LITTLE_SEEN
            };
            for (motor, _) in shares {
                notes[motor] = Some(note);
            }
            continue;
        }
        let same = merged.iter_mut().find_map(|(other, all)| {
            let rate = moves[*other].rate_of_same_paths(&moves[joint], noise)?;
            Some((all, rate))
        });
        match same {
            Some((all, rate)) => all.extend(shares.iter().map(|(m, share)| (*m, share * rate))),
            None => merged.push((joint, shares)),
        }
    }
    Drives {
        joints: merged.into_iter().map(|(_, shares)| shares).collect(),
        notes,
    }
}

/// Returns the same pictures, with the movement that drives each joint in place of the motor
/// positions.
pub(crate) fn as_joints(seen: &Observations, joints: &[Vec<Share>]) -> Observations {
    Observations {
        motors: seen
            .motors
            .iter()
            .map(|pose| moved_by(pose, joints))
            .collect(),
        ..seen.clone()
    }
}

/// Returns the movement that drives each joint, from the positions of the motors.
pub(crate) fn moved_by(motors: &[f64], joints: &[Vec<Share>]) -> Vec<f64> {
    let sum = |shares: &Vec<Share>| shares.iter().map(|(m, share)| share * motors[*m]).sum();
    joints.iter().map(sum).collect()
}

/// Returns how far `other` goes for each unit of `motor`, when the two never move apart. `None`
/// when they do.
fn together(seen: &Observations, motor: usize, other: usize) -> Option<f64> {
    let pairs = || (0..seen.motors.len()).map(|p| (seen.moved(p, motor), seen.moved(p, other)));
    let rate = pairs().map(|(a, b)| a * b).sum::<f64>() / pairs().map(|(a, _)| a * a).sum::<f64>();
    let way = pairs().map(|(_, b)| b.abs()).fold(0.0, f64::max);
    let apart = pairs()
        .map(|(a, b)| (b - rate * a).abs())
        .fold(0.0, f64::max);
    (rate != 0.0 && apart < TOGETHER * way).then_some(rate)
}

/// What one joint does to each point in the picture.
struct Moves {
    /// For each track, whether it moves with the joint. `None` when that is not clear.
    responses: Vec<Option<bool>>,
    /// For each track, the movements of the motor with the shift of the point in pixels.
    paths: Vec<Vec<(f64, Vector2<f64>)>>,
    /// Largest movement of the motor in the paths.
    reach: f64,
}

impl Moves {
    /// Collects the paths of all points from the poses in which only `joint` moves.
    fn new(single: &Observations, joint: usize, noise: f64) -> Self {
        let poses = single.poses_of_motor_alone(joint);
        let path = |track: &Track| -> Vec<(f64, Vector2<f64>)> {
            let Some(from) = track.pixels[0] else {
                return vec![];
            };
            let shift = |&pose: &usize| {
                let to = track.pixels[pose]?;
                let shift = Vector2::new(to[0] - from[0], to[1] - from[1]);
                Some((single.moved(pose, joint), shift))
            };
            poses.iter().filter_map(shift).collect()
        };
        let reach = poses.iter().map(|&pose| single.moved(pose, joint).abs());
        Self {
            responses: responses_to(single, joint, noise),
            paths: single.tracks.iter().map(path).collect(),
            reach: reach.fold(0.0, f64::max),
        }
    }

    /// Returns how far this motor would go for each unit of the other one, when both move the
    /// same points along the same paths. `None` when they do not, or when the paths are too
    /// short to tell.
    fn rate_of_same_paths(&self, other: &Self, noise: f64) -> Option<f64> {
        let count = |one: bool, two: bool| {
            let both = self.responses.iter().zip(&other.responses);
            both.filter(|(a, b)| **a == Some(one) && **b == Some(two))
                .count()
        };
        let (shared, apart) = (count(true, true), count(true, false) + count(false, true));
        if shared < FEWEST || shared <= CLEARLY * apart {
            return None;
        }
        let tracks: Vec<usize> = (0..self.paths.len())
            .filter(|&t| self.responses[t] == Some(true) && other.responses[t] == Some(true))
            .collect();
        let curves: Vec<_> = tracks
            .iter()
            .map(|&t| Some((curve(&self.paths[t])?, t)))
            .collect();
        let curves: Vec<_> = curves.into_iter().flatten().collect();
        let rates = curves.iter().filter_map(|(ours, track)| {
            let (ours, theirs) = (
                ours.row(0),
                curve(&other.paths[*track])?.row(0).into_owned(),
            );
            Some(theirs.dot(&ours) / ours.norm_squared())
        });
        let start = middle(rates.collect()).filter(|rate| *rate != 0.0)?;
        let miss = |rate: f64| {
            let misses = curves.iter().flat_map(|(curve, track)| {
                let near = other.paths[*track].iter();
                let near =
                    near.filter(move |(amount, _)| (rate * amount).abs() <= 1.05 * self.reach);
                near.map(move |(amount, shift)| (at(curve, rate * amount) - shift).norm())
            });
            middle(misses.collect()).unwrap_or(f64::INFINITY)
        };
        let rate = lowest(&miss, start);
        let lengths = curves
            .iter()
            .flat_map(|(_, t)| other.paths[*t].iter().map(|p| p.1.norm()));
        let long = middle(lengths.collect()).is_some_and(|length| length > LONG * noise);
        (long && miss(rate) < SAME * noise).then_some(rate)
    }
}

/// Returns the rate with the lowest `miss` near `start`. It goes by steps that become smaller,
/// first 5 and 10 percent of the start.
fn lowest(miss: &impl Fn(f64) -> f64, start: f64) -> f64 {
    let mut best = (miss(start), start);
    let mut step = 0.05 * start;
    while step.abs() > 1e-5 * start.abs() {
        let tries = [-2.0, -1.0, 1.0, 2.0].map(|n| best.1 + n * step);
        let better = tries.map(|rate| (miss(rate), rate));
        let better = better.into_iter().min_by(|a, b| a.0.total_cmp(&b.0));
        best = better.filter(|better| better.0 < best.0).unwrap_or(best);
        step *= 0.5;
    }
    best.1
}

/// Returns the first three powers of a movement.
fn powers(amount: f64) -> Vector3<f64> {
    Vector3::new(amount, amount.powi(2), amount.powi(3))
}

/// Returns the smooth curve through a path: the shift in pixels for each of the three powers of
/// the movement. `None` when the path has fewer than four places.
fn curve(path: &[(f64, Vector2<f64>)]) -> Option<Matrix3x2<f64>> {
    let (mut square, mut pull) = (Matrix3::zeros(), Matrix3x2::zeros());
    for (amount, shift) in path {
        let powers = powers(*amount);
        square += powers * powers.transpose();
        pull += powers * shift.transpose();
    }
    (path.len() > 3)
        .then(|| Some(square.try_inverse()? * pull))
        .flatten()
}

/// Returns the shift on a curve after a movement.
fn at(curve: &Matrix3x2<f64>, amount: f64) -> Vector2<f64> {
    curve.tr_mul(&powers(amount))
}

/// Returns the middle value, or `None` for an empty list.
fn middle(mut values: Vec<f64>) -> Option<f64> {
    values.sort_by(f64::total_cmp);
    values.get(values.len() / 2).copied()
}

#[cfg(test)]
mod tests {
    use super::*;

    const NOISE: f64 = 0.2;

    /// Twelve points. Each one goes where `place` puts it for the given motor positions.
    fn seen(motors: Vec<Vec<f64>>, place: impl Fn(usize, &[f64]) -> [f64; 2]) -> Observations {
        let track = |point: usize| {
            let pixels = motors.iter().map(|pose| Some(place(point, pose)));
            Track::new(0, pixels.collect())
        };
        Observations {
            picture_sizes: vec![[1280.0, 720.0]],
            tracks: (0..12).map(track).collect(),
            motors,
        }
    }

    fn one_by_one(motors: usize) -> Vec<Vec<f64>> {
        let mut poses = vec![vec![0.0; motors]];
        for motor in 0..motors {
            for step in [-0.45, -0.3, -0.15, 0.15, 0.3, 0.45] {
                let mut pose = vec![0.0; motors];
                pose[motor] = step;
                poses.push(pose);
            }
        }
        poses
    }

    /// A point on a wheel about (600, 300).
    fn on_wheel(point: usize, turn: f64) -> [f64; 2] {
        let angle = point as f64 + turn;
        let radius = 80.0 + 5.0 * point as f64;
        [600.0 + radius * angle.cos(), 300.0 + radius * angle.sin()]
    }

    #[test]
    fn two_motors_that_turn_one_wheel_drive_one_joint() {
        for rate in [0.8, -0.5] {
            let wheel = |point: usize, q: &[f64]| on_wheel(point, q[0] + rate * q[1]);
            let drives = find_drives(&seen(one_by_one(2), wheel), NOISE);
            assert_eq!(drives.joints.len(), 1);
            let [(0, one), (1, other)] = drives.joints[0][..] else {
                panic!("{:?}", drives.joints);
            };
            assert!(
                (one - 1.0).abs() < 1e-9 && (other - rate).abs() < 0.01,
                "{other}"
            );
            assert_eq!(drives.notes, [None, None]);
        }
    }

    #[test]
    fn a_wheel_that_a_second_motor_carries_has_a_joint_of_its_own() {
        let carried = |point: usize, q: &[f64]| {
            let [x, y] = on_wheel(point, q[1]);
            let (sin, cos) = q[0].sin_cos();
            [x * cos - y * sin, x * sin + y * cos]
        };
        assert_eq!(
            find_drives(&seen(one_by_one(2), carried), NOISE)
                .joints
                .len(),
            2
        );
    }

    #[test]
    fn motors_that_always_move_together_say_so() {
        for rate in [1.0, -2.0] {
            let steps = [0.0, -0.45, -0.3, -0.15, 0.15, 0.3, 0.45];
            let motors = steps.map(|step| vec![step, rate * step]).to_vec();
            let drives = find_drives(&seen(motors, |p, q| on_wheel(p, q[0])), NOISE);
            assert_eq!(drives.joints, [[(0, 0.5), (1, 0.5 / rate)]]);
            assert_eq!(drives.notes, [Some(ALWAYS_TOGETHER); 2]);
        }
    }

    #[test]
    fn a_motor_that_moves_nothing_drives_no_joint() {
        let mut motors = one_by_one(3);
        motors.iter_mut().for_each(|pose| pose[2] = 0.7);
        let drives = find_drives(&seen(motors, |p, q| on_wheel(p, q[1])), NOISE);
        assert_eq!(drives.joints, [[(1, 1.0)]]);
        assert_eq!(drives.notes, [Some(NOTHING_SEEN), None, Some(STOOD_STILL)]);
    }
}
