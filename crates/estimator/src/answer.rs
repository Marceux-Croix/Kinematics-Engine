//! Goes from the observations to the finished answer, step by step.
//!
//! What goes in: the observations and the `Structure`, which says which motors move which
//! points. What comes out: a `Fit` that explains the pictures, with what is not certain about
//! it. The steps:
//!
//! - Solve the machine with one joint for each drive, as turns and, where possible, as slides.
//! - Join two joints that share an axis (`merge`).
//! - Look for a motor that moves three or more parts: a closed ring or gears
//!   (`settle_linkage`).
//! - Try a second joint on a motor whose points do not all follow its joint (`coupled`).
//!
//! A richer machine nearly always fits a little better, so an addition stays only when it
//! clearly lowers the error.

use crate::{
    Fit, Observations, Structure,
    agreement::disagreement,
    best_leader::{Lead, with_best_leader},
    both_moved::unexplained_pairs,
    cameras::{fullest, put_back, with_first},
    common_slip::tilt_by_slip,
    coupled::{
        FEWEST, goes_two_ways, have_points, is_sure, own_points, poor_joints, slow_joints, split,
        strained_joints,
    },
    far_view::try_usual_lens,
    gears::{cost_with_gears, with_gears, without_gears},
    init::{FEWEST_POINTS, blank_fit, fine_options, mean_depth, rough_options, solve_all},
    kinds::settle_kinds,
    loose_branches::loose_branches,
    merge::{join_structure, joined, merge_one, move_alike},
    mirror::settle_mirrors,
    model::DISAGREE,
    one_view::with_best_view,
    parallel::side_by_side,
    picture_size::{is_held, too_small},
    second_part::may_have_second_part,
    separate::with_single_moves,
    settle_linkage::{settle_linkage, with_columns},
    settle_order::settle_order,
    shared_drift::tilt_by_drift,
    solver::{Options, covariance, fair_cost, solve},
    straight::may_slide,
    structure::find_structure,
};
use mechanism::JointKind;
use thiserror::Error;

/// Focal length of a usual webcam, as a multiple of the picture width.
const USUAL_FOCAL: f64 = 0.95;
/// A first solution is promising when its error for each sighting, as a square, is at most this many
/// times the square of the usual tracking error. In 14 first solutions of a robot hand, the right
/// ones had 1.05 to 1.25 and the wrong ones 2.1 to 2.6.
const PROMISING: f64 = 1.6;
/// Most tries to add a joint for a part that shares a motor.
const MOST_ADDED: usize = 4;
/// A second joint for one motor must lower the whole error by this share.
const CLEAR_SHARE: f64 = 0.03;
/// The note for a motor whose points are not all explained.
const NOT_ALL_FOLLOW: &str = "some points that this motor moves do not follow its joint";

/// Why there is no answer.
#[derive(Clone, Debug, Error, PartialEq)]
pub enum FitError {
    /// No motor moved enough points.
    #[error("no point moved with any motor")]
    NothingMoved,
    /// Points moved, but no machine was found that explains them.
    #[error("the pictures do not lead to an answer")]
    NoAnswer,
}

/// Calculates the machine and the cameras from the observations. `structure` comes from
/// `find_structure`, and `noise` is the usual tracking error in pixels. The answer is in the
/// frame of the first camera. The camera with the most sightings leads the calculation. Another
/// one leads when that explains the pictures better. When several cameras leave a joint in doubt, the
/// answer of one of them alone can take the place of the common answer.
pub fn fit(seen: &Observations, structure: &Structure, noise: f64) -> Result<Fit, FitError> {
    let alone = |seen: &Observations, camera: usize| {
        let structure = find_structure(seen, noise);
        let moves = &structure.as_joints(seen);
        let single = with_single_moves(moves, noise);
        let fit = solve_plainly(moves, &single, &structure, noise)?;
        Some(with_leader(fit, &with_first(seen, camera), camera, noise))
    };
    let quick = |leader: usize| Start::from_camera(seen, structure, noise, leader);
    let cost = |fit: &Fit| fair_cost(fit, &fit.structure.as_joints(seen), &fine_options(noise));
    let cameras = seen.picture_sizes.len();
    let first = with_best_leader(cameras, fullest(seen), quick, cost);
    with_best_view(first, seen, alone)
}

/// The first solution from all cameras together, with one of them as the leader. It has no check of
/// its joints, their order or their kinds yet.
struct Start<'a> {
    seen: &'a Observations,
    structure: &'a Structure,
    noise: f64,
    leader: usize,
    /// The observations with one column of movements for each joint and the leader as camera 0.
    moves: Observations,
    /// The same data, with poses added in which each joint moves alone.
    single: Observations,
    direct: Result<Fit, FitError>,
}

impl<'a> Start<'a> {
    fn from_camera(
        seen: &'a Observations,
        structure: &'a Structure,
        noise: f64,
        leader: usize,
    ) -> Self {
        let moves = with_first(&structure.as_joints(seen), leader);
        let single = with_single_moves(&moves, noise);
        let direct = match structure.drives.is_empty() {
            true => Err(FitError::NothingMoved),
            false => solve_all(&moves, &single, structure, noise, false),
        };
        Self {
            seen,
            structure,
            noise,
            leader,
            moves,
            single,
            direct,
        }
    }
}

impl Lead for Start<'_> {
    type Error = FitError;

    fn cost(&self) -> f64 {
        self.direct.as_ref().map_or(f64::INFINITY, |fit| {
            fair_cost(fit, &self.moves, &fine_options(self.noise))
        })
    }

    fn is_promising(&self) -> bool {
        let sightings: usize = self
            .moves
            .tracks
            .iter()
            .map(|track| track.pixels.iter().flatten().count())
            .sum();
        self.cost() <= PROMISING * self.noise * self.noise * sightings as f64
    }

    fn finish(&self) -> Result<Fit, FitError> {
        if self.structure.drives.is_empty() {
            return Err(FitError::NothingMoved);
        }
        let led = with_right_joints(
            self.moves.clone(),
            self.single.clone(),
            self.structure,
            self.noise,
            self.direct.clone(),
        )?;
        Ok(with_leader(led, self.seen, self.leader, self.noise))
    }
}

/// Gives the cameras of an answer their own numbers again, after `leader` led the calculation as
/// camera 0. `seen` has the own numbers.
fn with_leader(led: Fit, seen: &Observations, leader: usize, noise: f64) -> Fit {
    if leader == 0 {
        return led;
    }
    let mut fit = put_back(led, leader);
    // The unit of length is always the distance from the first camera.
    let depth = mean_depth(&fit);
    fit.rescale(1.0 / depth);
    let moves = fit.structure.as_joints(seen);
    fit.covariance = Some(covariance(&fit, &moves, &fine_options(noise)));
    fit
}

/// Solves the machine with one joint for each drive. Then joins joints that are one, and adds
/// joints for motors that move several parts. The answer is in the frame of the first camera in
/// `seen`. `direct` is the answer of `solve_all` without gears.
fn with_right_joints(
    seen: Observations,
    single: Observations,
    structure: &Structure,
    noise: f64,
    direct: Result<Fit, FitError>,
) -> Result<Fit, FitError> {
    let mut state = State {
        best: solve_from(&seen, &single, structure, noise, direct),
        structure: structure.clone(),
        seen,
        single,
        noise,
    };
    while state.join_same_axes() {}
    while state.find_linkage() {}
    let mut given_up = vec![];
    for _ in 0..MOST_ADDED {
        let suspects = state.suspects();
        let Some(joint) = suspects.into_iter().find(|joint| !given_up.contains(joint)) else {
            break;
        };
        if !state.add_part(joint) {
            given_up.push(joint);
        }
    }
    state.with_notes()
}

/// The machine as it is understood so far. Each step changes it.
struct State {
    /// The best answer so far.
    best: Result<Fit, FitError>,
    /// The structure that the points showed, before the machine was solved. It changes only
    /// when joints are joined or added.
    structure: Structure,
    /// The observations, with one column of movements for each joint.
    seen: Observations,
    /// The same data, with poses added in which each joint moves alone.
    single: Observations,
    /// The usual tracking error in pixels.
    noise: f64,
}

impl State {
    /// Makes one joint of two joints with the same axis. Returns whether there were any.
    fn join_same_axes(&mut self) -> bool {
        let (rough, fine) = (rough_options(self.noise), fine_options(self.noise));
        let best = self.best.as_ref().ok();
        let Some(merged) = best.and_then(|fit| merge_one(fit, &self.seen, &rough, &fine)) else {
            return false;
        };
        let (kept, gone, rate) = (merged.kept, merged.gone, merged.rate);
        self.structure = join_structure(&self.structure, kept, gone, rate);
        self.seen = joined(&self.seen, kept, gone, rate);
        self.single = with_single_moves(&self.seen, self.noise);
        self.best = Ok(checked(merged.fit, &self.seen, self.noise));
        true
    }

    /// Looks for a motor that moves three or more parts, through a closed ring or through
    /// gears. Returns whether it found one.
    fn find_linkage(&mut self) -> bool {
        let (seen, single, noise) = (&self.seen, &self.single, self.noise);
        let best = self.best.as_ref().ok();
        let suspects: Vec<usize> = match best {
            Some(fit) => {
                let mut poor = poor_joints(fit, &self.structure, seen, single, noise, FEWEST);
                poor.retain(|(joint, _)| fit.pins.is_empty() && self.is_alone(*joint));
                let poor = poor.into_iter().map(|(joint, _)| joint);
                let strained = strained_joints(fit, seen, noise).into_iter();
                poor.chain(strained.filter(|&joint| self.is_alone(joint)))
                    .collect()
            }
            None => (0..self.structure.drives.len()).collect(),
        };
        let found = suspects.into_iter().find_map(|joint| {
            let own = own_points(&self.structure, single, joint, noise);
            // The other joints stay as they are when they are known.
            let known = best.filter(|fit| (0..fit.solved.len()).any(|j| fit.doubt(j).is_none()));
            let blank = match known {
                Some(fit) => fit.clone(),
                None => blank_fit(seen, &self.structure, USUAL_FOCAL, false, noise),
            };
            settle_linkage(
                best,
                &self.structure,
                [seen, single],
                joint,
                &own,
                noise,
                &blank,
            )
        });
        let Some(fit) = found else { return false };
        let [seen, single] = [seen, single].map(|data| with_columns(data, &fit));
        self.structure = fit.structure.clone();
        self.best = Ok(checked(fit, &seen, noise));
        (self.seen, self.single) = (seen, single);
        true
    }

    /// Returns whether no other joint has the same motors as this one.
    fn is_alone(&self, joint: usize) -> bool {
        let drives = &self.structure.drives;
        drives
            .iter()
            .filter(|other| **other == drives[joint])
            .count()
            == 1
    }

    /// Returns the joints whose motor may move a second part.
    fn suspects(&self) -> Vec<usize> {
        let (seen, single, noise) = (&self.seen, &self.single, self.noise);
        let Ok(fit) = &self.best else {
            // Without an answer, any motor can be the one that moves several parts.
            return (0..self.structure.drives.len()).collect();
        };
        let poor = poor_joints(fit, &self.structure, seen, single, noise, FEWEST);
        let has_more = |(joint, lost): (usize, Vec<usize>)| {
            may_have_second_part(fit, seen, single, joint, &lost, noise).then_some(joint)
        };
        let mut suspects: Vec<usize> = poor.into_iter().filter_map(has_more).collect();
        // Two parts that slide apart on one motor look like one slow turn with a small error.
        // So the split itself has to show whether there are two.
        suspects.extend(slow_joints(fit, seen));
        suspects
    }

    /// Tries a second joint on the motor of a joint, and keeps it when it is clearly better.
    /// Returns whether it was kept.
    fn add_part(&mut self, joint: usize) -> bool {
        let (noise, fine) = (self.noise, fine_options(self.noise));
        let [seen, single] = [&self.seen, &self.single].map(|data| data.with_copy_of(joint));
        let added = self.structure.drives.len();
        let cost = |fit: &Fit, seen: &Observations| cost_with_gears(fit, seen, &fine, noise);
        let limit = self.best.as_ref().map_or(f64::INFINITY, |fit| {
            cost(fit, &self.seen) * (1.0 - CLEAR_SHARE)
        });
        // Two parts that slide apart look like one slow turn. When no joint is known yet, two
        // parts that are not certain are no loss.
        let may_be_unsure = self.best.as_ref().is_ok_and(|fit| {
            let mut all = 0..fit.solved.len();
            slow_joints(fit, &self.seen).contains(&joint)
                && all.all(|joint| fit.doubt(joint).is_some())
        });
        let solved = |trial: &Structure| {
            let fit = solve_structure(&seen, &single, trial, noise).ok()?;
            let both = [joint, added];
            let are_parts = match may_be_unsure {
                true => have_points(&fit, both),
                false => is_sure(&fit, both),
            };
            let are_two = are_parts && !move_alike(&fit, both);
            are_two.then(|| (cost(&fit, &seen), fit, trial.clone()))
        };
        let better = side_by_side(&split(&self.structure, &self.single, joint, noise), solved)
            .into_iter()
            .flatten()
            .filter(|(cost, ..)| *cost < limit)
            // Parts side by side come first. Another order must be clearly better.
            .reduce(|first, other| {
                if other.0 < first.0 * (1.0 - CLEAR_SHARE) {
                    other
                } else {
                    first
                }
            });
        let Some((_, fit, structure)) = better else {
            return false;
        };
        (self.best, self.structure) = (Ok(fit), structure);
        (self.seen, self.single) = (seen, single);
        true
    }

    /// Returns the final answer, with a note for each motor that still has unexplained points.
    fn with_notes(self) -> Result<Fit, FitError> {
        let mut best = self.best?;
        let mut slow = slow_joints(&best, &self.seen).into_iter();
        best.is_strained = !strained_joints(&best, &self.seen, self.noise).is_empty()
            || slow.any(|j| goes_two_ways(&self.structure, &self.single, j, self.noise));
        // So few points cannot make a part, but they show that something is missing.
        let poor = poor_joints(
            &best,
            &self.structure,
            &self.seen,
            &self.single,
            self.noise,
            FEWEST_POINTS,
        );
        for (joint, _) in poor {
            for (motor, _) in &self.structure.drives[joint] {
                best.structure.notes[*motor].get_or_insert(NOT_ALL_FOLLOW);
            }
        }
        Ok(best)
    }
}

/// Returns the best answer for a given set of joints, checked. `single` has poses in which each
/// joint moves alone. The kind of each joint (turn or slide) comes from the data.
fn solve_structure(
    seen: &Observations,
    single: &Observations,
    structure: &Structure,
    noise: f64,
) -> Result<Fit, FitError> {
    let direct = solve_all(seen, single, structure, noise, false);
    solve_from(seen, single, structure, noise, direct)
}

/// The same as `solve_structure`, when the answer of `solve_all` without gears is already there.
fn solve_from(
    seen: &Observations,
    single: &Observations,
    structure: &Structure,
    noise: f64,
    direct: Result<Fit, FitError>,
) -> Result<Fit, FitError> {
    let fine = fine_options(noise);
    let may_slide = may_slide(single, structure, noise);
    let turning = search(seen, single, structure, noise, direct);
    let best = if may_slide.contains(&true) {
        let kind = |slides: &bool| match slides {
            true => JointKind::Sliding,
            false => JointKind::Rotating,
        };
        let sliding = Structure {
            kinds: may_slide.iter().map(kind).collect(),
            ..structure.clone()
        };
        let direct = solve_all(seen, single, &sliding, noise, false);
        let sliding = search(seen, single, &sliding, noise, direct);
        let cost = |fit: &Fit| cost_with_gears(fit, seen, &fine, noise);
        [sliding, turning]
            .into_iter()
            .flatten()
            .min_by(|a, b| cost(a).total_cmp(&cost(b)))
            .ok_or(FitError::NoAnswer)?
    } else {
        turning?
    };
    Ok(settled(best, seen, &may_slide, noise))
}

/// The same for a machine in which every motor turns one joint directly. Returns `None` when
/// something may slide, or when gears explain the data better. This saves most of the time.
fn solve_plainly(
    seen: &Observations,
    single: &Observations,
    structure: &Structure,
    noise: f64,
) -> Option<Fit> {
    let may_slide = may_slide(single, structure, noise);
    if may_slide.contains(&true) {
        return None;
    }
    let fit = solve_all(seen, single, structure, noise, false).ok()?;
    let is_plain = with_gears(&fit, seen, &fine_options(noise)).is_none();
    is_plain.then(|| settled(fit, seen, &may_slide, noise))
}

/// Compares an answer with a usual lens, with its mirror images, with other orders of its joints
/// and with other kinds of joints. Returns the best of them, checked.
fn settled(best: Fit, seen: &Observations, may_slide: &[bool], noise: f64) -> Fit {
    let (rough, fine) = (rough_options(noise), fine_options(noise));
    let best = try_usual_lens(best, seen, &rough, &fine);
    let best = settle_mirrors(best, seen, &rough, &fine);
    let order = best.structure.parent.clone();
    let (mut best, other_orders) = settle_order(best, seen);
    if best.structure.parent != order {
        // The mirror images belonged to the wrong order.
        best = settle_mirrors(best, seen, &rough, &fine);
    }
    best.others.extend(other_orders);
    let best = settle_kinds(best, seen, may_slide, &rough, &fine);
    checked(best, seen, noise)
}

/// Returns the answer in its usual size (the mean distance of the points from the camera is 1),
/// with how sure each part of it is.
fn checked(mut fit: Fit, seen: &Observations, noise: f64) -> Fit {
    let fine = fine_options(noise);
    (fit.disagreement, fit.shared_tilt) = disagreement(&fit, seen, &fine);
    fit.too_small = shows_little(&fit, seen, &fine);
    fit.loose = loose_branches(&fit, seen);
    fit.unexplained_pair = unexplained_pairs(&fit, seen, noise);
    let depth = mean_depth(&fit);
    fit.rescale(1.0 / depth);
    fit.covariance = Some(covariance(&fit, seen, &fine));
    fit
}

/// Returns for each joint whether its part is too small or too plain in the picture to show its
/// axis, or whether its points drift along the part.
fn shows_little(fit: &Fit, seen: &Observations, options: &Options) -> Vec<bool> {
    let slips = tilt_by_slip(fit, seen, options).into_iter();
    let tilts = slips
        .zip(tilt_by_drift(fit, seen, options))
        .map(|(a, b)| a.max(b));
    let is_tilted = |(joint, tilt): (usize, f64)| tilt > DISAGREE && !is_held(fit, joint);
    let tilted = tilts.enumerate().map(is_tilted);
    let small = too_small(fit, seen).into_iter();
    small.zip(tilted).map(|(one, other)| one || other).collect()
}

/// Returns the best answer for joints of the given kinds, with gears where they clearly help.
/// `direct` is the answer of `solve_all` without gears.
fn search(
    seen: &Observations,
    single: &Observations,
    structure: &Structure,
    noise: f64,
    direct: Result<Fit, FitError>,
) -> Result<Fit, FitError> {
    let fine = fine_options(noise);
    let released = direct.as_ref().ok().map(|fit| with_gears(fit, seen, &fine));
    Ok(match (direct, released) {
        (Ok(direct), Some(None)) => direct,
        // A wrong gear ratio also spoils the start, so the whole search runs again with free
        // ratios.
        (direct, released) => {
            let again = solve_all(seen, single, structure, noise, true).ok();
            let pruned = again.as_ref().and_then(|fit| with_gears(fit, seen, &fine));
            let plain = again.as_ref().map(|fit| without_gears(fit, seen, &fine));
            let all = [direct.ok(), released.flatten(), again, pruned, plain];
            all.into_iter()
                .flatten()
                .map(|fit| (cost_with_gears(&fit, seen, &fine, noise), fit))
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .ok_or(FitError::NoAnswer)?
                .1
        }
    })
}

/// Solves an earlier answer again with more data. It does not search, so the structure of the
/// machine stays as it is. `noise` is the usual tracking error in pixels.
pub fn refine(fit: &Fit, seen: &Observations, noise: f64) -> Fit {
    let seen = &fit.structure.as_joints(seen);
    solve(fit.clone(), seen, &fine_options(noise))
}

/// Solves again with more data as `refine` does, and then checks each joint, so that
/// `Fit::doubt` tells which ones need more data.
pub fn examine(fit: &Fit, seen: &Observations, noise: f64) -> Fit {
    let fit = refine(fit, seen, noise);
    let seen = &fit.structure.as_joints(seen);
    compared(fit, seen, &fine_options(noise))
}

/// Returns a solved answer with a new check of each joint. `seen` has one column of movements
/// for each joint.
pub(crate) fn compared(mut fit: Fit, seen: &Observations, options: &Options) -> Fit {
    (fit.disagreement, fit.shared_tilt) = disagreement(&fit, seen, options);
    fit.too_small = shows_little(&fit, seen, options);
    fit.loose = loose_branches(&fit, seen);
    fit.unexplained_pair = unexplained_pairs(&fit, seen, fit.noise);
    fit.unproven.clear();
    fit
}
