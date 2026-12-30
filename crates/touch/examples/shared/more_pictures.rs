//! Pictures of a learned machine in more positions, which are chosen in several ways.

use crate::lesson::{Lesson, NOISE};
use estimator::{Fit, Observations, best_for_motor};
use motion::{ContactChecker, Surroundings};
use nalgebra::{DMatrix, DVector, Point2};
use rand::{RngExt, SeedableRng, rngs::StdRng};

/// Positions that are compared for each one that is added, as in the learner.
const CANDIDATES: usize = 12;
/// Most turn of a motor from its start, in radians.
const REACH: f64 = 0.6;

#[allow(dead_code)] // Not every example uses every way.
#[derive(Clone, Copy, PartialEq)]
pub enum Way {
    /// Any free position.
    Random,
    /// The free position that shows the axis of one motor the best, one motor after another.
    Best,
    /// Any free position with the spot at the same pixel.
    SamePixel,
    /// The best one for a motor of those with the spot at the same pixel.
    BestSamePixel,
}

/// Returns the observations of a lesson with `count` more positions, chosen one after another.
pub fn with_more(lesson: &Lesson, way: Way, count: usize) -> Observations {
    let design = &lesson.case.design;
    let around = Surroundings {
        table: design.table,
        ..Default::default()
    };
    let checker = ContactChecker::new(&design.mechanism, &around, 0.005);
    let mut rng = StdRng::seed_from_u64(5);
    let mut seen = lesson.case.seen.clone();
    let start = seen.motors[0].clone();
    let spot = farthest_spot(&lesson.fit);
    for round in 0..count {
        let mut candidates = vec![];
        while candidates.len() < CANDIDATES {
            let pose = start.iter().map(|at| at + rng.random_range(-REACH..REACH));
            let mut pose: Vec<f64> = pose.collect();
            if matches!(way, Way::SamePixel | Way::BestSamePixel) {
                match held(&lesson.fit, spot, &start, pose) {
                    Some(held) => pose = held,
                    None => continue,
                }
            }
            if checker.is_free(&pose) {
                candidates.push(pose);
            }
        }
        let best = match way {
            Way::Random | Way::SamePixel => None,
            Way::Best | Way::BestSamePixel => {
                best_for_motor(&lesson.fit, &seen, NOISE, round % start.len(), &candidates)
            }
        };
        lesson.film(&mut seen, &[candidates.swap_remove(best.unwrap_or(0))]);
    }
    seen
}

/// The point of the last part that is the farthest from its joint.
fn farthest_spot(fit: &Fit) -> usize {
    let last = fit.screws.len() - 1;
    let own = (0..fit.points.len()).filter(|&t| fit.structure.link_of_track[t] == Some(last));
    let away = |track: usize| {
        let point = fit.points[track]?;
        Some((
            track,
            (fit.screws[last].nearest_to(&point).through - point).norm(),
        ))
    };
    let far = own.filter_map(away).max_by(|a, b| a.1.total_cmp(&b.1));
    far.expect("the last part has points").0
}

/// The pixel of a point when the motors are at `pose`.
fn pixel(fit: &Fit, spot: usize, start: &[f64], pose: &[f64]) -> Option<Point2<f64>> {
    let mut place = fit.points[spot]?;
    for joint in (0..pose.len()).rev() {
        let turn = fit.ratios[joint] * (pose[joint] - start[joint]);
        place = fit.screws[joint].motion(turn) * place;
    }
    fit.lenses[0].project(&(fit.to_camera[0] * place))
}

/// The position near `pose` at which the point is at the pixel of the start.
fn held(fit: &Fit, spot: usize, start: &[f64], mut pose: Vec<f64>) -> Option<Vec<f64>> {
    let goal = pixel(fit, spot, start, start)?;
    for _ in 0..30 {
        let here = pixel(fit, spot, start, &pose)?;
        let slopes: Option<Vec<_>> = (0..pose.len())
            .map(|joint| {
                let mut moved = pose.clone();
                moved[joint] += 1e-6;
                Some((pixel(fit, spot, start, &moved)? - here) / 1e-6)
            })
            .collect();
        let slopes = slopes?;
        let effect = DMatrix::from_fn(2, pose.len(), |row, joint| slopes[joint][row]);
        let away = DVector::from_column_slice((goal - here).as_slice());
        let square = &effect * effect.transpose() + DMatrix::identity(2, 2);
        let step = effect.transpose() * square.cholesky()?.solve(&away);
        let share = (0.3 / step.amax().max(1e-12)).min(1.0);
        pose.iter_mut()
            .zip(step.iter())
            .for_each(|(q, step)| *q += share * step);
    }
    let miss = (pixel(fit, spot, start, &pose)? - goal).norm();
    let inside = pose
        .iter()
        .zip(start)
        .all(|(q, at)| (q - at).abs() <= REACH);
    (miss < 0.5 && inside).then_some(pose)
}
