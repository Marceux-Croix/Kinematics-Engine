//! Tells how far an axis may be off because the points of its part drift together.
//!
//! What goes in: a finished answer and the observations. What comes out: for each joint, the turn
//! of its axis that the drift can cause. Points can slide along a part while it turns, all of them
//! in a similar way. The axis takes up most of this drift, and every part of the data then gives
//! nearly the same wrong axis. But a turn about a wrong axis never fits the drift completely. The
//! rest shows in the errors: near one position of the joint, the points miss in the same
//! direction. Random errors cancel there.

use crate::{
    Fit, Observations,
    residuals::{Motions, error},
    solver::{Options, changes_for},
};

/// The way of a joint is divided into this many equal pieces, from its largest movement to one
/// side to the same movement to the other side.
const PIECES: usize = 12;

/// The drift that the axis took up turns it by this many times the turn that the rest shows. In
/// three joints that were off by 5.3 to 9.4 degrees, the rest showed 0.8 to 1.2 degrees.
const TAKEN_UP: f64 = 5.0;

/// Returns for each joint how far (radians) the drift of the points on its part may have turned
/// its axis.
///
/// The errors in one piece of the way count as one error, however many pixels there are. The
/// linear step of the solver tells how far they pull the axis. At the best answer the pulls of
/// all pieces cancel, so the result is the root of the sum of their squares, as for a standard
/// deviation from groups of errors that are not independent.
pub(crate) fn tilt_by_drift(fit: &Fit, seen: &Observations, options: &Options) -> Vec<f64> {
    let joints = fit.screws.len();
    let motions = Motions::new(fit, seen);
    let farthest: Vec<f64> = (0..joints)
        .map(|joint| {
            let all = (0..seen.motors.len()).map(|pose| seen.moved(pose, joint).abs());
            all.fold(0.0, f64::max)
        })
        .collect();
    let changes = changes_for(
        fit,
        seen,
        options,
        PIECES * joints,
        |number, track, pose| {
            let (joint, piece) = (number / PIECES, number % PIECES);
            if fit.structure.link_of_track[track] != Some(joint)
                || piece_of(seen.moved(pose, joint), farthest[joint]) != Some(piece)
            {
                return None;
            }
            // `error` is divided by the blur, and a shift is in pixels.
            let miss = error(fit, seen, &motions, track, pose)?;
            Some(miss * seen.tracks[track].blur_at(pose))
        },
    );
    let tilt = |joint: usize| {
        let start = fit.screw_start(joint);
        let of_piece = |piece: usize| {
            let change = changes.column(joint * PIECES + piece);
            change[start].powi(2) + change[start + 1].powi(2)
        };
        TAKEN_UP * (0..PIECES).map(of_piece).sum::<f64>().sqrt()
    };
    (0..joints).map(tilt).collect()
}

/// Returns the piece of the way in which a joint is after a movement. `None` for a joint that
/// never moved.
fn piece_of(moved: f64, farthest: f64) -> Option<usize> {
    let share = (moved / farthest + 1.0) / 2.0;
    (farthest > 0.0).then(|| ((share * PIECES as f64) as usize).min(PIECES - 1))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        init::fine_options,
        model::DISAGREE,
        solver::solve,
        test_arm::{JOINTS, arm, pictures},
    };

    const LAST: usize = JOINTS - 1;

    /// Solves the arm from pictures in which the points of the last part are off by `shift`.
    /// Returns the tilt of the last joint that the check tells, and the true one.
    fn told_and_true(shift: impl Fn(usize, f64) -> f64) -> [f64; 2] {
        // The last part is small in the picture, so that a drift turns its axis far.
        let mut truth = arm();
        let axis = truth.screws[LAST];
        for point in truth.points.iter_mut().skip(8 * LAST).flatten() {
            *point = axis.through + (*point - axis.through) * 0.3;
        }
        let seen = pictures(&truth, |track, turn| match track >= 8 * LAST {
            true => [shift(track, turn), 0.0],
            false => [0.0; 2],
        });
        let options = fine_options(0.4);
        let fit = solve(truth.clone(), &seen, &options);
        let wrong = fit.screws[LAST]
            .direction
            .angle(&truth.screws[LAST].direction);
        [tilt_by_drift(&fit, &seen, &options)[LAST], wrong]
    }

    #[test]
    fn points_that_drift_together_are_noticed() {
        let [told, wrong] = told_and_true(|_, turn| 2.0 * turn.powi(2));
        println!("told {told:.4}, true {wrong:.4}");
        assert!(wrong > DISAGREE && told > DISAGREE);
    }

    #[test]
    fn errors_of_the_same_size_that_differ_by_point_are_no_drift() {
        let [told, wrong] = told_and_true(|track, turn| {
            2.0 * (97.0 * turn + 2.4 * track as f64).sin() * turn.powi(2)
        });
        println!("told {told:.4}, true {wrong:.4} without a common drift");
        assert!(wrong < DISAGREE && told < DISAGREE);
    }

    #[test]
    fn exact_pictures_show_no_drift() {
        assert!(told_and_true(|_, _| 0.0)[0] < 1e-6);
    }

    #[test]
    fn each_movement_belongs_to_one_piece() {
        assert_eq!(piece_of(-2.0, 2.0), Some(0));
        assert_eq!(piece_of(0.0, 2.0), Some(PIECES / 2));
        assert_eq!(piece_of(2.0, 2.0), Some(PIECES - 1));
        assert_eq!(piece_of(0.0, 0.0), None);
    }
}
