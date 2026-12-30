//! Chooses between a closed ring and gears, when one motor moves three or more parts.
//!
//! What goes in: the observations, and the points that the motor of one joint moves. What comes
//! out: the better machine, with the reasons for doubt. Both kinds are solved with all the
//! data, and the better one must win clearly. Otherwise the answer keeps the other one in
//! `Fit::others`, and the joints on which the two differ do not count as known.

use crate::{
    Fit, Observations, Structure,
    init::{fine_options, rough_options},
    linkage_check::has_unknown_part,
    linkage_views::{Eye, machines},
    mirror::settle_mirrors,
    same_machine::is_same_machine,
    solver::fair_cost,
};

/// The better machine must win by this many squared standard deviations of the pixel error.
const CLEAR_WIN: f64 = 25.0;
/// It must also win by this share of the whole error, because the errors of real tracks are not
/// all random.
const CLEAR_SHARE: f64 = 0.03;
/// A motor that always turned less than this (radians, 40 degrees) does not show how a linkage
/// is connected. In pictures, turns of 0.45 gave wrong answers with small errors.
const WIDE_ENOUGH: f64 = 0.7;

/// Returns the machine with a closed ring or with gears, whichever is better. `own` are the
/// points that the motor of `joint` moves, `single` has poses in which each joint moves alone,
/// and `blank` holds what is known of the cameras and of the other joints. `None` when no such
/// machine is found, or when `best` explains the pictures better. The caller must still check
/// the answer (`agreement`).
pub(crate) fn settle_linkage(
    best: Option<&Fit>,
    structure: &Structure,
    [seen, single]: [&Observations; 2],
    joint: usize,
    own: &[usize],
    noise: f64,
    blank: &Fit,
) -> Option<Fit> {
    let eyes: Vec<Eye> = (0..seen.picture_sizes.len())
        .map(|camera| Eye::new([seen, single], camera, joint, own))
        .collect();
    let (answers, looks) = machines(&eyes, structure, blank, noise);
    let mut answers = answers.into_iter();
    let (cost, mut fit) = answers.next()?;
    let fine = fine_options(noise);
    if best.is_some_and(|best| fair_cost(best, seen, &fine) < cost) {
        return None;
    }
    let clear = clear_win(&fit, cost);
    let data = with_columns(seen, &fit);
    fit = settle_mirrors(fit, &data, &rough_options(noise), &fine);
    fit.has_unknown_part = has_unknown_part(&fit, &looks);
    let turns = (1..single.motors.len()).map(|pose| single.moved(pose, joint));
    fit.has_short_turn = turns.into_iter().all(|turn| turn.abs() < WIDE_ENOUGH);
    // While the answer is in doubt, the next best machine stays in the list even when it is
    // clearly worse. The next pose can then be the one on which the two differ the most.
    let in_doubt = fit.has_unknown_part || fit.has_short_turn;
    let rivals = answers
        .enumerate()
        .take_while(|(index, (other, _))| *other < cost + clear || in_doubt && *index == 0)
        .map(|(_, (_, rival))| rival);
    let rivals: Vec<Fit> = rivals
        .filter(|rival| !is_same_machine(&fit, rival))
        .collect();
    fit.others.extend(rivals);
    Some(fit)
}

/// Returns how much lower the cost of the better answer must be to be believed. `fit` is the
/// better answer and `cost` its cost.
pub(crate) fn clear_win(fit: &Fit, cost: f64) -> f64 {
    (CLEAR_WIN * (fit.pixel_error / 1.177).powi(2)).max(CLEAR_SHARE * cost)
}

/// Returns the data with one column of movements for each joint of the answer. A joint that
/// shares its motor gets a copy of that column, and a passive joint a column of zeros.
pub(crate) fn with_columns(seen: &Observations, fit: &Fit) -> Observations {
    let mut seen = seen.clone();
    for joint in seen.motor_count()..fit.screws.len() {
        let drives = &fit.structure.drives;
        let same =
            (0..joint).find(|&other| !drives[joint].is_empty() && drives[other] == drives[joint]);
        seen = match same {
            Some(original) => seen.with_copy_of(original),
            None => seen.with_still_motor(),
        };
    }
    seen
}
