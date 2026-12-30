//! Finds how one rigid part moves when nothing is known of its joints, except the direction of
//! the axes about which it turns.
//!
//! What goes in: the pixels of some points of the part in several poses, the lens and the
//! direction of the axis. What comes out: a turn and a shift of the part for each pose, in the
//! plane at right angles to the axis, and the places of its points. All of these are solved
//! together by damped least squares. The size of the result is free: one camera sees a near
//! small part and a far large one alike. The step is needed for linkages, where the joints of a
//! part can be found only after its motion is known.

use crate::{Screw, residuals::pixel_by_position};
use mechanism::Lens;
use nalgebra::{
    DMatrix, DVector, Isometry3, Matrix2, Matrix2x3, Matrix3, Point2, Point3, Rotation2,
    Translation3, UnitQuaternion, Vector2, Vector3,
};

/// One point seen in one pose.
#[derive(Clone, Copy)]
pub(crate) struct Look {
    /// The number of the pose among the poses of the calculation.
    pub pose: usize,
    /// The number of the point among the points of the part.
    pub point: usize,
    /// Where the point was seen.
    pub pixel: [f64; 2],
    /// How many times less exact than usual the pixel is.
    pub blur: f64,
}

/// The motion of a part in the plane at right angles to an axis, pose by pose. The turn goes
/// about the origin of the frame of the camera, then comes the shift.
#[derive(Clone)]
pub(crate) struct PartMotion {
    /// The turn in each pose, in radians.
    pub turns: Vec<f64>,
    /// The shift in each pose, along the two directions of `Screw::sideways`.
    pub shifts: Vec<Vector2<f64>>,
    /// Places of the points at the reference pose.
    pub points: Vec<Point3<f64>>,
    /// Usual error in pixels.
    pub error: f64,
}

/// Poses farther from the reference are added in steps of this size, in the unit of the motor.
const WIDER: f64 = 0.3;
/// Most rounds of one solution.
const ITERATIONS: usize = 25;
/// The error in pixels of a point that is behind the camera.
const BEHIND: f64 = 1e4;

/// All that is needed to calculate the motion of one part.
pub(crate) struct Part<'a> {
    /// The lens of the camera.
    pub lens: &'a Lens,
    /// The axis. Only its direction counts.
    pub axis: &'a Screw,
    /// Movement of the motor in each pose. The first is the reference.
    pub amounts: &'a [f64],
    /// The sightings of the points of the part.
    pub looks: &'a [Look],
    /// The usual tracking error in pixels.
    pub noise: f64,
}

/// Returns the motion of a part that went on about the same place, `farther` times as far. It
/// is the start for a new pose: between two poses a part can turn so far that no small step
/// leads from one to the other.
fn went_on(turn: f64, shift: Vector2<f64>, farther: f64) -> (f64, Vector2<f64>) {
    /// A smaller turn than this (radians) counts as a straight shift, because its center is too
    /// uncertain.
    const STRAIGHT: f64 = 1e-3;
    let next = turn * farther;
    if turn.abs() < STRAIGHT {
        return (next, shift * farther);
    }
    let still = |turn: f64| Matrix2::identity() - Rotation2::new(turn).into_inner();
    let center = still(turn).try_inverse().map(|back| back * shift);
    let gone = center.map_or(shift * farther, |center| still(next) * center);
    (next, gone)
}

impl Look {
    /// Returns predicted minus seen pixel, divided by the blur, so that a less exact pixel
    /// counts less.
    fn miss(&self, found: &Point2<f64>) -> Vector2<f64> {
        (found - Point2::from(self.pixel)) / self.blur
    }
}

impl Part<'_> {
    /// Finds the motion from a first guess of the places of the points. It begins with the
    /// poses near the reference and adds the others step by step. `None` when a system cannot
    /// be solved.
    pub fn solve(&self, start: Vec<Point3<f64>>) -> Option<PartMotion> {
        let poses = self.amounts.len();
        let mut motion = PartMotion {
            turns: vec![0.0; poses],
            shifts: vec![Vector2::zeros(); poses],
            points: start,
            error: f64::INFINITY,
        };
        let farthest = self.amounts.iter().map(|a| a.abs()).fold(0.0, f64::max);
        let mut known: Vec<usize> = vec![0];
        let mut reach = 0.0;
        while reach < farthest {
            reach += WIDER;
            let near = |pose: &usize| self.amounts[*pose].abs() <= reach;
            let mut added: Vec<usize> = (0..poses)
                .filter(near)
                .filter(|p| !known.contains(p))
                .collect();
            added.sort_by(|a, b| self.amounts[*a].abs().total_cmp(&self.amounts[*b].abs()));
            if added.is_empty() {
                continue;
            }
            for pose in added {
                let away = |other: &&usize| (self.amounts[**other] - self.amounts[pose]).abs();
                let nearest = known.iter().min_by(|a, b| away(a).total_cmp(&away(b)));
                let nearest = *nearest.expect("the reference is known");
                let farther = self.farther(nearest, pose);
                (motion.turns[pose], motion.shifts[pose]) =
                    went_on(motion.turns[nearest], motion.shifts[nearest], farther);
                known.push(pose);
            }
            motion = self.refine(motion, &known)?;
        }
        motion.error = self.usual_error(&motion);
        Some(motion)
    }

    /// Finds the motion in all poses when it is known in a few of them. `points` are the places
    /// of the points, `few` the known poses, and `rough` the motion in these, in the same
    /// order.
    pub fn follow(
        &self,
        points: &[Point3<f64>],
        few: &[usize],
        rough: &PartMotion,
    ) -> Option<PartMotion> {
        let poses = self.amounts.len();
        let mut motion = PartMotion {
            turns: vec![0.0; poses],
            shifts: vec![Vector2::zeros(); poses],
            points: points.to_vec(),
            error: f64::INFINITY,
        };
        for pose in 0..poses {
            let away = |at: &usize| (self.amounts[few[*at]] - self.amounts[pose]).abs();
            let nearest = (0..few.len()).min_by(|a, b| away(a).total_cmp(&away(b)))?;
            let farther = self.farther(few[nearest], pose);
            (motion.turns[pose], motion.shifts[pose]) =
                went_on(rough.turns[nearest], rough.shifts[nearest], farther);
        }
        self.refine_all(motion)
    }

    /// Returns how many times as far the motor went in `pose` as in the pose `known`. It
    /// returns 1 when `known` is too near the reference, or when the two are on different sides
    /// of it.
    fn farther(&self, known: usize, pose: usize) -> f64 {
        const LITTLE: f64 = 0.05;
        let [from, to] = [known, pose].map(|pose| self.amounts[pose]);
        if from.abs() < LITTLE || from * to < 0.0 {
            1.0
        } else {
            to / from
        }
    }

    /// Solves all poses and points again from a good start, and calculates the usual error.
    pub fn refine_all(&self, motion: PartMotion) -> Option<PartMotion> {
        let all: Vec<usize> = (0..self.amounts.len()).collect();
        let mut motion = self.refine(motion, &all)?;
        motion.error = self.usual_error(&motion);
        Some(motion)
    }

    /// Returns the place of one point that moves with a known motion, and its usual error in
    /// pixels. All sightings in `looks` must be of this point. `None` when there are fewer than
    /// four, or when the point goes behind the camera.
    pub fn place_point(
        &self,
        motion: &PartMotion,
        start: Point3<f64>,
    ) -> Option<(Point3<f64>, f64)> {
        const FEWEST: usize = 4;
        if self.looks.len() < FEWEST {
            return None;
        }
        let mut point = start;
        for _ in 0..12 {
            let (mut square, mut pull) = (Matrix3::zeros(), Vector3::zeros());
            for look in self.looks {
                let place = self.place(motion, look.pose);
                let there = place * point;
                let found = self.lens.project(&there)?;
                let error = look.miss(&found);
                let weight = (6.0 * self.noise / error.norm()).min(1.0);
                let effect = pixel_by_position(self.lens, &there)
                    * place.rotation.to_rotation_matrix().into_inner()
                    / look.blur;
                square += effect.tr_mul(&effect) * weight;
                pull += effect.tr_mul(&error) * weight;
            }
            let damped = square + Matrix3::identity() * (1e-7 * square.trace());
            let step = damped.try_inverse()? * pull;
            point -= step;
            if step.norm() < 1e-7 * point.coords.norm() {
                break;
            }
        }
        let alone = PartMotion {
            points: vec![point],
            ..motion.clone()
        };
        let own: Vec<Look> = self
            .looks
            .iter()
            .map(|look| Look { point: 0, ..*look })
            .collect();
        let judge = Part {
            looks: &own,
            ..*self
        };
        Some((point, judge.usual_error(&alone)))
    }

    /// Returns the motion of the part in space in one pose.
    fn place(&self, motion: &PartMotion, pose: usize) -> Isometry3<f64> {
        let [a, b] = self.axis.sideways();
        let shift = a * motion.shifts[pose].x + b * motion.shifts[pose].y;
        Isometry3::from_parts(
            Translation3::from(shift),
            UnitQuaternion::from_axis_angle(&self.axis.direction, motion.turns[pose]),
        )
    }

    /// Returns the pixel error of one sighting, or `None` when the point is behind the camera.
    fn error(&self, motion: &PartMotion, look: &Look) -> Option<Vector2<f64>> {
        let place = self.place(motion, look.pose) * motion.points[look.point];
        Some(look.miss(&self.lens.project(&place)?))
    }

    /// Returns the middle pixel error over all sightings.
    fn usual_error(&self, motion: &PartMotion) -> f64 {
        let errors = self.looks.iter().map(|look| self.error(motion, look));
        let mut errors: Vec<f64> = errors.map(|e| e.map_or(BEHIND, |e| e.norm())).collect();
        errors.sort_by(f64::total_cmp);
        errors
            .get(errors.len() / 2)
            .copied()
            .unwrap_or(f64::INFINITY)
    }

    /// Improves the motion in the given poses and the places of the points, by damped least
    /// squares. The first of `poses` must be the reference, which does not move. The points are
    /// eliminated first, as in `solver`.
    fn refine(&self, mut motion: PartMotion, poses: &[usize]) -> Option<PartMotion> {
        let limit = 6.0 * self.noise;
        let looks: Vec<&Look> = self
            .looks
            .iter()
            .filter(|look| poses.contains(&look.pose))
            .collect();
        let cost = |motion: &PartMotion| -> f64 {
            let one = |look: &&Look| match self.error(motion, look).map(|e| e.norm()) {
                Some(error) if error <= limit => error * error,
                Some(error) => limit * (2.0 * error - limit),
                None => BEHIND * BEHIND,
            };
            looks.iter().map(one).sum()
        };
        let column = |pose: usize| poses.iter().position(|&p| p == pose).filter(|&at| at > 0);
        let columns: Vec<Option<usize>> = (0..self.amounts.len()).map(column).collect();
        let [a, b] = self.axis.sideways();
        let mut now = cost(&motion);
        let mut damping = 1e-3;
        for _ in 0..ITERATIONS {
            let size = 3 * (poses.len() - 1);
            let mut square = DMatrix::<f64>::zeros(size, size);
            let mut pull = DVector::<f64>::zeros(size);
            let count = motion.points.len();
            let mut own = vec![(Matrix3::<f64>::zeros(), Vector3::<f64>::zeros()); count];
            let mut mixed: Vec<Vec<(usize, Matrix3<f64>)>> = vec![vec![]; count];
            for look in &looks {
                let Look {
                    pose, point, blur, ..
                } = **look;
                let Some(error) = self.error(&motion, look) else {
                    continue;
                };
                let weight = (limit / error.norm()).min(1.0);
                let place = self.place(&motion, pose);
                let there = place * motion.points[point];
                let by_place = pixel_by_position(self.lens, &there) / blur;
                let by_point: Matrix2x3<f64> =
                    by_place * place.rotation.to_rotation_matrix().into_inner();
                own[point].0 += by_point.tr_mul(&by_point) * weight;
                own[point].1 += by_point.tr_mul(&error) * weight;
                let Some(index) = columns[pose] else { continue };
                let turned = there.coords - place.translation.vector;
                let ways = [self.axis.direction.cross(&turned), a, b];
                let by_pose: Matrix2x3<f64> = by_place * Matrix3::from_columns(&ways);
                let start = 3 * (index - 1);
                let mut block = square.fixed_view_mut::<3, 3>(start, start);
                block += by_pose.tr_mul(&by_pose) * weight;
                let mut part = pull.fixed_rows_mut::<3>(start);
                part += by_pose.tr_mul(&error) * weight;
                mixed[point].push((start, by_pose.tr_mul(&by_point) * weight));
            }
            let mut better = false;
            for _ in 0..8 {
                let step = self.step(&square, &pull, &own, &mixed, damping);
                let Some((by_pose, by_point)) = step else {
                    damping *= 10.0;
                    continue;
                };
                let mut next = motion.clone();
                for &pose in poses {
                    if let Some(index) = columns[pose] {
                        let change = by_pose.fixed_rows::<3>(3 * (index - 1));
                        next.turns[pose] -= change[0];
                        next.shifts[pose] -= Vector2::new(change[1], change[2]);
                    }
                }
                for (point, change) in next.points.iter_mut().zip(&by_point) {
                    *point -= change;
                }
                let then = cost(&next);
                if then < now {
                    better = now - then > 1e-7 * now;
                    (motion, now) = (next, then);
                    damping = (damping * 0.2_f64).max(1e-10);
                    break;
                }
                damping *= 6.0;
            }
            if !better {
                break;
            }
        }
        now.is_finite().then_some(motion)
    }

    /// Returns one step: the change of the turn and shift of each pose, and the change of each
    /// point. Both must be subtracted. `square` and `pull` are the system of the poses, `own`
    /// that of each point, and `mixed` couples the two. `None` when the system cannot be
    /// solved.
    #[allow(clippy::type_complexity)]
    fn step(
        &self,
        square: &DMatrix<f64>,
        pull: &DVector<f64>,
        own: &[(Matrix3<f64>, Vector3<f64>)],
        mixed: &[Vec<(usize, Matrix3<f64>)>],
        damping: f64,
    ) -> Option<(DVector<f64>, Vec<Vector3<f64>>)> {
        let mut reduced = square.clone();
        for index in 0..reduced.nrows() {
            reduced[(index, index)] *= 1.0 + damping;
            reduced[(index, index)] += 1e-9;
        }
        let mut right = pull.clone();
        let inverses: Vec<Matrix3<f64>> = own
            .iter()
            .map(|(square, _)| {
                let damped = square
                    + Matrix3::from_diagonal(&square.diagonal()) * damping
                    + Matrix3::identity() * 1e-9;
                damped.try_inverse().unwrap_or_else(Matrix3::zeros)
            })
            .collect();
        for ((inverse, (_, gradient)), blocks) in inverses.iter().zip(own).zip(mixed) {
            for (row, block) in blocks {
                let weighted = block * inverse;
                let mut part = right.fixed_rows_mut::<3>(*row);
                part -= weighted * gradient;
                for (column, other) in blocks {
                    let mut place = reduced.fixed_view_mut::<3, 3>(*row, *column);
                    place -= weighted * other.transpose();
                }
            }
        }
        let by_pose = reduced.cholesky()?.solve(&right);
        let by_point = inverses.iter().zip(own).zip(mixed);
        let by_point = by_point.map(|((inverse, (_, gradient)), blocks)| {
            let pulled = blocks.iter().fold(*gradient, |sum, (row, block)| {
                sum - block.tr_mul(&by_pose.fixed_rows::<3>(*row).into_owned())
            });
            inverse * pulled
        });
        let by_point = by_point.collect();
        Some((by_pose, by_point))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_part_goes_on_about_the_same_place() {
        let center = Vector2::new(0.3, -0.1);
        let at = |turn: f64| center - Rotation2::new(turn) * center;
        let (turn, shift) = went_on(0.2, at(0.2), 5.0);
        assert!((turn - 1.0).abs() < 1e-12 && (shift - at(1.0)).norm() < 1e-12);
        let (turn, shift) = went_on(0.0, Vector2::new(0.1, 0.0), 3.0);
        assert!(turn == 0.0 && (shift - Vector2::new(0.3, 0.0)).norm() < 1e-12);
    }
}
