//! Goes from the pictures to the finished answer, step by step.

use crate::{
    Fit, Observations, Structure,
    agreement::disagreement,
    cameras::{fullest, put_back, with_first},
    coupled::{
        FEWEST, goes_two_ways, have_points, is_sure, own_points, poor_joints, slow_joints, split,
        strained_joints,
    },
    far_view::try_usual_lens,
    gears::{cost_with_gears, with_gears, without_gears},
    init::{FEWEST_POINTS, blank_fit, fine_options, mean_depth, rough_options, solve_all},
    kinds::settle_kinds,
    merge::{join_structure, joined, merge_one, move_alike},
    mirror::settle_mirrors,
    parallel::side_by_side,
    second_part::may_have_second_part,
    separate::with_single_moves,
    settle_linkage::{settle_linkage, with_columns},
    solver::{covariance, solve},
    straight::may_slide,
};
use mechanism::JointKind;
use thiserror::Error;

/// Focal length of a usual webcam, as a multiple of the picture width.
const USUAL_FOCAL: f64 = 0.95;
/// Most joints that are added for parts that share a motor.
const MOST_ADDED: usize = 4;
/// A second joint for one motor must lower the whole error by this share.
const CLEAR_SHARE: f64 = 0.03;
const NOT_ALL_FOLLOW: &str = "some points that this motor moves do not follow its joint";

#[derive(Debug, Error, PartialEq)]
pub enum FitError {
    #[error("no point moved with any motor")]
    NothingMoved,
    #[error("the pictures do not lead to an answer")]
    NoAnswer,
}

/// `noise` is the usual tracking error in pixels.
pub fn fit(seen: &Observations, structure: &Structure, noise: f64) -> Result<Fit, FitError> {
    if structure.drives.is_empty() {
        return Err(FitError::NothingMoved);
    }
    let moves = &structure.as_joints(seen);
    let leader = fullest(moves);
    if leader == 0 {
        return with_right_joints(moves, structure, noise);
    }
    let led = with_right_joints(&with_first(moves, leader), structure, noise)?;
    let mut fit = put_back(led, leader);
    let moves = fit.structure.as_joints(seen);
    fit.covariance = Some(covariance(&fit, &moves, &fine_options(noise)));
    Ok(fit)
}

/// Solves the machine with one joint for each drive. Then joins joints that are one, and
/// adds joints for motors that move several parts. The answer is in the frame of the first
/// camera.
fn with_right_joints(
    seen: &Observations,
    structure: &Structure,
    noise: f64,
) -> Result<Fit, FitError> {
    let single = with_single_moves(seen, noise);
    let mut state = State {
        best: solve_structure(seen, &single, structure, noise),
        structure: structure.clone(),
        seen: seen.clone(),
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

/// The machine as it is understood so far.
struct State {
    best: Result<Fit, FitError>,
    /// What the points showed before the machine was solved.
    structure: Structure,
    seen: Observations,
    /// The same with poses in which each joint moves alone.
    single: Observations,
    noise: f64,
}

impl State {
    /// Makes one joint of two joints with the same axis. Tells whether there were any.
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

    /// Looks for a motor that moves three or more parts, as a loop or with gears. Tells
    /// whether it found one.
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

    /// Whether the joint is the only one on its motor.
    fn is_alone(&self, joint: usize) -> bool {
        let drives = &self.structure.drives;
        drives
            .iter()
            .filter(|other| **other == drives[joint])
            .count()
            == 1
    }

    /// Joints whose motor may move a second part.
    fn suspects(&self) -> Vec<usize> {
        let (seen, single, noise) = (&self.seen, &self.single, self.noise);
        let Ok(fit) = &self.best else {
            // Without an answer, any motor may be the one that moves several parts.
            return (0..self.structure.drives.len()).collect();
        };
        let poor = poor_joints(fit, &self.structure, seen, single, noise, FEWEST);
        let has_more = |(joint, lost): (usize, Vec<usize>)| {
            may_have_second_part(fit, seen, single, joint, &lost, noise).then_some(joint)
        };
        let mut suspects: Vec<usize> = poor.into_iter().filter_map(has_more).collect();
        // Two parts that slide apart on one motor look like one slow turn. Its error can be
        // small, so the split has to show whether there are two.
        suspects.extend(slow_joints(fit, seen));
        suspects
    }

    /// Gives the motor of a joint a second joint, where that is clearly better. Tells
    /// whether it is.
    fn add_part(&mut self, joint: usize) -> bool {
        let (noise, fine) = (self.noise, fine_options(self.noise));
        let [seen, single] = [&self.seen, &self.single].map(|data| data.with_copy_of(joint));
        let added = self.structure.drives.len();
        let cost = |fit: &Fit, seen: &Observations| cost_with_gears(fit, seen, &fine, noise);
        let limit = self.best.as_ref().map_or(f64::INFINITY, |fit| {
            cost(fit, &self.seen) * (1.0 - CLEAR_SHARE)
        });
        // Two parts that slide apart look like one slow turn. Where nothing is known yet, two
        // parts that are not certain are then no loss.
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

    /// The answer, with what is still not explained.
    fn with_notes(self) -> Result<Fit, FitError> {
        let mut best = self.best?;
        let mut slow = slow_joints(&best, &self.seen).into_iter();
        best.is_strained = !strained_joints(&best, &self.seen, self.noise).is_empty()
            || slow.any(|j| goes_two_ways(&self.structure, &self.single, j, self.noise));
        // Fewer points are too few for a part, but they show that something is missing.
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

/// The answer for a given set of joints. `single` has poses in which each joint moves
/// alone.
fn solve_structure(
    seen: &Observations,
    single: &Observations,
    structure: &Structure,
    noise: f64,
) -> Result<Fit, FitError> {
    let (rough, fine) = (rough_options(noise), fine_options(noise));
    let may_slide = may_slide(single, structure, noise);
    let turning = search(seen, single, structure, noise);
    let mut best = if may_slide.contains(&true) {
        let kind = |slides: &bool| match slides {
            true => JointKind::Sliding,
            false => JointKind::Rotating,
        };
        let sliding = Structure {
            kinds: may_slide.iter().map(kind).collect(),
            ..structure.clone()
        };
        let sliding = search(seen, single, &sliding, noise);
        let cost = |fit: &Fit| cost_with_gears(fit, seen, &fine, noise);
        [sliding, turning]
            .into_iter()
            .flatten()
            .min_by(|a, b| cost(a).total_cmp(&cost(b)))
            .ok_or(FitError::NoAnswer)?
    } else {
        turning?
    };
    best = try_usual_lens(best, seen, &rough, &fine);
    best = settle_mirrors(best, seen, &rough, &fine);
    best = settle_kinds(best, seen, &may_slide, &rough, &fine);
    Ok(checked(best, seen, noise))
}

/// The answer at its usual size, with how sure each part of it is.
fn checked(mut fit: Fit, seen: &Observations, noise: f64) -> Fit {
    let fine = fine_options(noise);
    fit.disagreement = disagreement(&fit, seen, &fine);
    let depth = mean_depth(&fit);
    fit.rescale(1.0 / depth);
    fit.covariance = Some(covariance(&fit, seen, &fine));
    fit
}

/// The best answer for joints of the given kinds, with gears where they clearly help.
fn search(
    seen: &Observations,
    single: &Observations,
    structure: &Structure,
    noise: f64,
) -> Result<Fit, FitError> {
    let fine = fine_options(noise);
    let direct = solve_all(seen, single, structure, noise, false);
    let released = direct.as_ref().ok().map(|fit| with_gears(fit, seen, &fine));
    Ok(match (direct, released) {
        (Ok(direct), Some(None)) => direct,
        // Wrong ratios also spoil the start, so the search runs again with gears.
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

/// Solves again with more data, starting from an earlier answer to part of it.
pub fn refine(fit: &Fit, seen: &Observations, noise: f64) -> Fit {
    let seen = &fit.structure.as_joints(seen);
    solve(fit.clone(), seen, &fine_options(noise))
}

/// Solves again with more data like `refine`, and then checks each joint, so that
/// `Fit::doubt` tells which ones need more.
pub fn examine(fit: &Fit, seen: &Observations, noise: f64) -> Fit {
    let mut fit = refine(fit, seen, noise);
    let seen = &fit.structure.as_joints(seen);
    fit.disagreement = disagreement(&fit, seen, &fine_options(noise));
    fit
}
