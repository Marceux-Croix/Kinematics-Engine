//! Improves a rough answer until its predicted pixels agree with the seen ones as well as
//! possible.
//!
//! What goes in: a `Fit` (a guess of cameras, joints and points) and the observations. What
//! comes out: the fit with the lowest cost that small steps can reach. The cost is the sum of
//! the squared pixel errors, in which points far off count less, with small charges for unusual
//! lenses and gears and large ones for loops that do not close.
//!
//! The method is damped least squares (Levenberg-Marquardt): in each round it takes the errors
//! as linear in the unknowns and solves for the best step. The damping makes the step shorter
//! when the last one did not help. Each point has only three unknowns of its own, so the points
//! are eliminated first, and the shared unknowns (cameras, joints, pins) come from a small
//! dense system (the Schur complement). This makes the calculation fast enough. It finds only
//! the nearest low place of the cost, so other modules supply several starts.

use crate::{
    Fit, Observations, Screw,
    facts::Facts,
    model::{CAMERA_SIZE, LENS_SIZE, SCREW_SIZE},
    parallel::shared_out,
    residuals::{Motions, error, row},
    sums::{PointBlock, Sums},
};
use nalgebra::{DMatrix, DVector, Matrix3, Vector2, Vector3};

/// Settings of one solution.
pub(crate) struct Options<'a> {
    /// Most rounds.
    pub iterations: usize,
    /// The search ends when a round lowers the cost by less than this share.
    pub enough: f64,
    /// Limit in pixels. An error above it pulls with constant force and not with growing force,
    /// so that wrong points do not decide the answer.
    pub robust: f64,
    /// Whether points far off lose nearly all their pull. This is right only for an answer that
    /// is nearly right, because only that one can tell which points are wrong.
    pub fades: bool,
    /// How strongly the lens is held near usual values, because a few pictures hardly show it.
    pub lens_prior: f64,
    /// How strongly gear ratios are pulled toward one to one.
    pub gear_prior: f64,
    /// Which unknowns may change.
    pub free: Free,
    /// Facts from outside the pictures.
    pub facts: Option<&'a Facts>,
}

impl Options<'_> {
    /// Returns the cost of one pixel error. `error` is a distance in pixels.
    pub(crate) fn loss(&self, error: f64) -> f64 {
        if self.fades {
            self.robust.powi(2) * (error / self.robust).powi(2).ln_1p()
        } else {
            huber(error, self.robust)
        }
    }

    /// Returns how much a point with this error pulls, as a share of its pull in plain least
    /// squares.
    fn weight(&self, error: f64) -> f64 {
        if self.fades {
            1.0 / (1.0 + (error / self.robust).powi(2))
        } else {
            (self.robust / error).min(1.0)
        }
    }
}

/// Which unknowns the solver may change. The others stay as they are.
#[derive(Clone, Copy, PartialEq)]
pub(crate) enum Free {
    /// All cameras, joints, pins and points.
    Everything,
    /// All but the lenses. The places of the cameras may change.
    EverythingButLenses,
    /// Only the axis and the ratio of one joint.
    Screw(usize),
    /// The axis and the ratio of one joint, and the points.
    ScrewAndPoints(usize),
}

/// Holds an unknown still: so large a number in its place on the diagonal of the system makes
/// its step practically zero.
const HOLD: f64 = 1e15;

/// The range of focal lengths of webcams, as multiples of the picture width: views from 90 to
/// 35 degrees. Inside this range no value is preferred.
const FOCAL_RANGE: [f64; 2] = [0.5, 1.6];
/// How much stronger than `lens_prior` the pull back into that range is. Clear data can still
/// win, for a camera of another kind.
const FOCAL_PULL: f64 = 2000.0;

/// The usual range of the first number for distortion, to both sides of zero. The errors of
/// followed points are not random, and they can look like a strongly bent picture. Without a
/// limit, the lens takes up these errors, and the whole machine becomes wrong with it. See
/// `docs/trials/lens-hold.md`.
const USUAL_BEND: f64 = 0.1;
/// How much stronger than `lens_prior` the pull back into that range is.
const BEND_PULL: f64 = 1e5;
/// The same for the second number for distortion, which is held near zero. The points on a
/// machine do not show it apart from the first one.
const SECOND_PULL: f64 = 1e6;

/// Returns, for each of the two numbers for distortion, the strength of its pull and how far
/// the number is outside its range.
fn bend_excess(radial: [f64; 2]) -> [(f64, f64); 2] {
    let first = radial[0] - radial[0].clamp(-USUAL_BEND, USUAL_BEND);
    [(BEND_PULL, first), (SECOND_PULL, radial[1])]
}

/// Returns how far a focal length is outside the usual range, as a logarithm. Zero inside the
/// range.
pub(crate) fn focal_excess(fit: &Fit, camera: usize) -> f64 {
    let lens = &fit.lenses[camera];
    let share = lens.focal / (2.0 * lens.center[0]);
    (share / share.clamp(FOCAL_RANGE[0], FOCAL_RANGE[1])).ln()
}

/// The focal length of a usual webcam, as a multiple of the picture width: a view of 55
/// degrees.
///
/// The parts of a linkage turn about parallel axes, which hardly show the lens when the camera
/// looks along them. For such a machine the lens is pulled gently toward this value.
const USUAL_FOCAL: f64 = 0.95;
/// The strength of that pull, as a multiple of `lens_prior`. It stands for two thirds of all
/// webcams between 43 and 68 degrees. It is weak on purpose: the errors of one part are alike
/// in many tracks and pictures, and in real tracks seven of them counted as one.
const USUAL_PULL: f64 = 8.0;

/// Returns how far the focal length is from the usual one, as a logarithm. Zero for a machine
/// on which each motor moves one part, because this pull does not apply there.
fn focal_from_usual(fit: &Fit, camera: usize) -> f64 {
    let lens = &fit.lenses[camera];
    match fit.moves_several_parts() {
        true => (lens.focal / (2.0 * lens.center[0]) / USUAL_FOCAL).ln(),
        false => 0.0,
    }
}

/// The cost of a point that the fit puts behind its camera, where it has no pixel.
pub(crate) const PENALTY_BEHIND: f64 = 1e4;
/// How strongly loops must close. A gap of a thousandth of the distance to the camera, at one
/// of the two places where a pin is checked, costs as much as an error of three pixels.
const CLOSE_PULL: f64 = 9e6;
/// How strongly axes in `Fit::parallel` stay parallel: one degree costs as much as an error of
/// 30 pixels.
pub(crate) const TIE_PULL: f64 = 3e6;

/// The linear system of one round (the normal equations): products of the derivatives of all
/// errors.
struct Normal {
    /// Products of the shared unknowns with each other.
    shared: DMatrix<f64>,
    /// How the cost pulls on each shared unknown.
    gradient: DVector<f64>,
    /// The part of each track's point, and how it is coupled to the shared unknowns.
    points: Vec<PointBlock>,
}

/// Improves a fit step by step and returns it with its new `pixel_error`. A step counts only
/// when it lowers the cost, so the result is never worse than the start. When no step helps,
/// the damping grows, which makes the next try shorter.
pub(crate) fn solve(mut fit: Fit, seen: &Observations, options: &Options) -> Fit {
    let mut cost = total_cost(&fit, seen, options);
    let mut damping = 1e-3;
    for _ in 0..options.iterations {
        let mut normal = build(&fit, seen, options);
        hold_still(&mut normal, &fit, options);
        let mut improved = false;
        for _ in 0..8 {
            let Some((shared, points)) = step(&normal, damping) else {
                damping *= 10.0;
                continue;
            };
            let next = fit.apply(shared.as_slice(), &points);
            let next_cost = total_cost(&next, seen, options);
            if next_cost < cost {
                improved = cost - next_cost > options.enough * cost;
                (fit, cost) = (next, next_cost);
                damping = (damping * 0.2).max(1e-12);
                break;
            }
            damping *= 6.0;
        }
        if !improved {
            break;
        }
    }
    fit.pixel_error = median_error(&fit, seen);
    fit
}

/// Keeps the axis directions that the facts cannot show as they are. The covariance does not use
/// this, because the pictures still do not know such an axis any better.
fn hold_still(normal: &mut Normal, fit: &Fit, options: &Options) {
    let still = options.facts.map(Facts::still).unwrap_or_default();
    for motor in still {
        for index in fit.screw_start(motor)..fit.screw_start(motor) + 2 {
            normal.shared[(index, index)] += HOLD;
        }
    }
}

/// Returns the tracks that take part in the calculation.
fn used_tracks(fit: &Fit, seen: &Observations) -> Vec<usize> {
    let tracks = 0..seen.tracks.len();
    tracks.filter(|&track| fit.uses(track)).collect()
}

/// Returns the poses in which a track was seen.
fn poses_of(seen: &Observations, track: usize) -> impl Iterator<Item = usize> {
    let pixels = seen.tracks[track].pixels.iter().enumerate();
    pixels.filter_map(|(pose, pixel)| pixel.map(|_| pose))
}

/// Returns the cost that `solve` makes small: the pixel errors, and the charges for unusual
/// lenses, gear ratios, open loops, axes that are not parallel and outside facts that are
/// missed. Points that the fit does not use cost nothing here; see `fair_cost`.
pub(crate) fn total_cost(fit: &Fit, seen: &Observations, options: &Options) -> f64 {
    let motions = Motions::new(fit, seen);
    let losses = shared_out(&used_tracks(fit, seen), |&track| {
        let loss = |pose| match error(fit, seen, &motions, track, pose) {
            Some(error) => options.loss(error.norm()),
            None => PENALTY_BEHIND,
        };
        poses_of(seen, track).map(loss).collect::<Vec<f64>>()
    });
    // Always summed in the same order, so that rounding, and with it the result, does not
    // depend on the threads.
    let pixels: f64 = losses.iter().flatten().sum();
    let lenses: f64 = fit
        .lenses
        .iter()
        .flat_map(|lens| bend_excess(lens.radial))
        .map(|(pull, excess)| pull * options.lens_prior * excess * excess)
        .sum();
    let bends: f64 = fit
        .lenses
        .iter()
        .flat_map(|lens| lens.radial)
        .map(|k| options.lens_prior * k * k)
        .sum();
    let views: f64 = (0..fit.lenses.len())
        .map(|camera| {
            let outside = FOCAL_PULL * focal_excess(fit, camera).powi(2);
            let unusual = USUAL_PULL * focal_from_usual(fit, camera).powi(2);
            options.lens_prior * (outside + unusual)
        })
        .sum();
    let gears: f64 = (0..fit.ratios.len())
        .filter(|&motor| fit.has_gear(motor))
        .map(|motor| options.gear_prior * fit.ratios[motor].ln().powi(2))
        .sum();
    let loops: f64 = motions
        .loops
        .iter()
        .map(|closed| closed.gap.norm_squared())
        .sum();
    let ties: f64 = fit
        .parallel
        .iter()
        .map(|pair| across(fit, *pair).norm_squared())
        .sum();
    let facts = options.facts.map_or(0.0, |facts| facts.cost(fit));
    pixels + lenses + bends + views + gears + CLOSE_PULL * loops + TIE_PULL * ties + facts
}

/// Returns the cost for a comparison of two answers. A point on the machine that an answer
/// leaves out costs as much as one that it explains badly. So no answer looks better because it
/// dropped points.
pub(crate) fn fair_cost(fit: &Fit, seen: &Observations, options: &Options) -> f64 {
    let left_out = (0..seen.tracks.len())
        .filter(|&track| fit.structure.link_of_track[track].is_some() && !fit.uses(track));
    let sightings: usize = left_out
        .map(|track| seen.tracks[track].pixels.iter().flatten().count())
        .sum();
    total_cost(fit, seen, options) + sightings as f64 * options.loss(3.0 * options.robust)
}

/// Returns the cross product of the axes of two joints. It is zero when they are parallel at
/// the reference pose, and its length is the sine of the angle between them.
fn across(fit: &Fit, [one, other]: [usize; 2]) -> Vector3<f64> {
    fit.screws[one]
        .direction
        .cross(&fit.screws[other].direction)
}

/// Adds the pull that keeps the axes in `Fit::parallel` parallel to the system.
fn tie(normal: &mut Normal, fit: &Fit) {
    for &pair in &fit.parallel {
        let error = across(fit, pair);
        let [one, other] = pair.map(|joint| fit.screws[joint]);
        let turned = |screw: &Screw| screw.sideways().map(|side| side.cross(&screw.direction));
        let [a, b] = turned(&one).map(|change| change.cross(&other.direction));
        let [c, d] = turned(&other).map(|change| one.direction.cross(&change));
        let [first, second] = pair.map(|joint| fit.screw_start(joint));
        let effects = [(first, a), (first + 1, b), (second, c), (second + 1, d)];
        for (row, effect) in effects {
            normal.gradient[row] += TIE_PULL * effect.dot(&error);
            for (column, with) in effects {
                normal.shared[(row, column)] += TIE_PULL * effect.dot(&with);
            }
        }
    }
}

/// Returns the cost of an error (the Huber loss): its square up to `limit`, and above it a
/// straight line, so that a few large errors do not decide the answer.
pub(crate) fn huber(error: f64, limit: f64) -> f64 {
    if error <= limit {
        error * error
    } else {
        limit * (2.0 * error - limit)
    }
}

/// Returns the cost of the pixel errors of one track, over the poses in which it was seen.
/// Errors above `limit` (pixels) count only in proportion.
pub(crate) fn track_cost(
    fit: &Fit,
    seen: &Observations,
    motions: &Motions,
    track: usize,
    limit: f64,
) -> f64 {
    (0..seen.motors.len())
        .filter(|&pose| seen.tracks[track].pixels[pose].is_some())
        .map(|pose| match error(fit, seen, motions, track, pose) {
            Some(error) => huber(error.norm(), limit),
            None => PENALTY_BEHIND,
        })
        .sum()
}

/// Returns the middle pixel error over all used tracks and poses. Infinite when there is none.
fn median_error(fit: &Fit, seen: &Observations) -> f64 {
    let motions = Motions::new(fit, seen);
    let mut errors: Vec<f64> = used_tracks(fit, seen)
        .into_iter()
        .flat_map(|track| poses_of(seen, track).map(move |pose| (track, pose)))
        .filter_map(|(track, pose)| error(fit, seen, &motions, track, pose))
        .map(|error: Vector2<f64>| error.norm())
        .collect();
    if errors.is_empty() {
        return f64::INFINITY;
    }
    let middle = errors.len() / 2;
    *errors.select_nth_unstable_by(middle, f64::total_cmp).1
}

/// Builds the linear system for one round from all pixel errors and all charges, for the
/// unknowns that `options` leaves free.
fn build(fit: &Fit, seen: &Observations, options: &Options) -> Normal {
    let size = fit.shared_size();
    let motions = Motions::with_slopes(fit, seen);
    let mut normal = Normal {
        shared: DMatrix::zeros(size, size),
        gradient: DVector::zeros(size),
        points: vec![PointBlock::empty(); seen.tracks.len()],
    };
    let tracks = used_tracks(fit, seen);
    let sums = shared_out(&tracks, |&track| {
        let mut sums: Vec<Sums> = vec![];
        let mut room = vec![];
        for pose in 0..seen.motors.len() {
            let Some(row) = row(fit, seen, &motions, track, pose, &mut room) else {
                continue;
            };
            if !sums.last().is_some_and(|last| last.fits(&row)) {
                sums.push(Sums::for_row(&row));
            }
            let last = sums.last_mut().expect("one was just added");
            last.add(&row, options.weight(row.error.norm()));
            room = row.shared;
        }
        sums
    });
    // Always in the same order, so that rounding, and with it the result, does not depend on
    // the threads.
    for (track, sums) in tracks.into_iter().zip(sums) {
        for sums in &sums {
            normal.take(sums, track);
        }
    }
    for closed in motions
        .loops
        .iter()
        .filter(|closed| closed.gap_slopes.ncols() == size)
    {
        let slopes = &closed.gap_slopes;
        normal.shared.gemm_tr(CLOSE_PULL, slopes, slopes, 1.0);
        normal
            .gradient
            .gemv_tr(CLOSE_PULL, slopes, &closed.gap, 1.0);
    }
    tie(&mut normal, fit);
    if let Some(facts) = options.facts {
        facts.add_to(fit, &mut normal.shared, &mut normal.gradient);
    }
    if fit.moves_several_parts() {
        // No picture shows how far a second camera is shifted along parallel axes. A little
        // more resistance to every change of its numbers stops rounding errors from moving it
        // far away.
        const INERTIA: f64 = 1e-6;
        for index in CAMERA_SIZE..fit.lenses.len() * CAMERA_SIZE {
            normal.shared[(index, index)] *= 1.0 + INERTIA;
        }
    }
    for (camera, lens) in fit.lenses.iter().enumerate() {
        let start = camera * CAMERA_SIZE;
        let excess = focal_excess(fit, camera);
        if excess != 0.0 {
            normal.shared[(start, start)] += FOCAL_PULL * options.lens_prior;
            normal.gradient[start] += FOCAL_PULL * options.lens_prior * excess;
        }
        for (index, (pull, excess)) in bend_excess(lens.radial).into_iter().enumerate() {
            let at = start + 1 + index;
            normal.shared[(at, at)] += options.lens_prior;
            normal.gradient[at] += options.lens_prior * lens.radial[index];
            if excess != 0.0 {
                normal.shared[(at, at)] += pull * options.lens_prior;
                normal.gradient[at] += pull * options.lens_prior * excess;
            }
        }
        if fit.moves_several_parts() {
            normal.shared[(start, start)] += USUAL_PULL * options.lens_prior;
            normal.gradient[start] +=
                USUAL_PULL * options.lens_prior * focal_from_usual(fit, camera);
        }
        if options.free == Free::EverythingButLenses {
            for index in 0..LENS_SIZE {
                normal.shared[(start + index, start + index)] += HOLD;
            }
        }
    }
    for motor in 0..fit.screws.len() {
        let index = fit.screw_start(motor) + 4;
        if fit.has_gear(motor) {
            normal.shared[(index, index)] += options.gear_prior;
            normal.gradient[index] += options.gear_prior * fit.ratios[motor].ln();
        } else if !fit.screws[motor].slides() || fit.is_passive(motor) {
            normal.shared[(index, index)] += HOLD;
        }
    }
    for motor in (0..fit.screws.len()).filter(|&motor| !fit.solved[motor]) {
        for index in fit.screw_start(motor)..fit.screw_start(motor) + SCREW_SIZE {
            normal.shared[(index, index)] += HOLD;
        }
    }
    if let Free::Screw(motor) | Free::ScrewAndPoints(motor) = options.free {
        let free = fit.screw_start(motor)..fit.screw_start(motor) + SCREW_SIZE;
        for index in (0..size).filter(|index| !free.contains(index)) {
            normal.shared[(index, index)] += HOLD;
        }
    }
    if let Free::Screw(_) = options.free {
        for block in &mut normal.points {
            block.square = Matrix3::zeros();
            block.coupling.clear();
        }
    }
    normal
}

impl Normal {
    /// Adds the sums of one track to the system.
    fn take(&mut self, sums: &Sums, track: usize) {
        sums.spread(
            &mut self.shared,
            &mut self.gradient,
            &mut self.points[track],
        );
    }
}

/// A step: the change of each shared unknown, and of each point that takes part.
type Step = (DVector<f64>, Vec<Option<Vector3<f64>>>);

/// Solves the linear system for one step. A larger `damping` gives a shorter and safer step.
/// `None` when the system cannot be solved.
fn step(normal: &Normal, damping: f64) -> Option<Step> {
    let mut reduced = normal.shared.clone();
    for index in 0..reduced.nrows() {
        let diagonal = reduced[(index, index)];
        reduced[(index, index)] += damping * diagonal + 1e-9;
    }
    let mut right = -&normal.gradient;
    let inverses: Vec<Option<Matrix3<f64>>> = normal
        .points
        .iter()
        .map(|block| {
            let damped = block.square + Matrix3::from_diagonal(&block.square.diagonal()) * damping;
            damped.try_inverse().filter(|_| block.square.trace() > 0.0)
        })
        .collect();
    eliminate_points(normal, &inverses, &mut reduced, &mut right);
    let shared = reduced.cholesky()?.solve(&right);
    let points = normal
        .points
        .iter()
        .zip(&inverses)
        .map(|(block, inverse)| {
            let pulled = block
                .coupling
                .iter()
                .fold(block.gradient, |sum, (column, pull)| {
                    sum + pull * shared[*column]
                });
            inverse.map(|inverse| -(inverse * pulled))
        })
        .collect();
    Some((shared, points))
}

/// Takes the points out of the system (the Schur complement). Afterwards `reduced` and `right`
/// hold a system of the shared unknowns only. It takes into account that each point follows to
/// its best place.
fn eliminate_points(
    normal: &Normal,
    inverses: &[Option<Matrix3<f64>>],
    reduced: &mut DMatrix<f64>,
    right: &mut DVector<f64>,
) {
    for (block, inverse) in normal.points.iter().zip(inverses) {
        let Some(inverse) = inverse else { continue };
        for (a, pull) in &block.coupling {
            let weighted = inverse * pull;
            right[*a] += weighted.dot(&block.gradient);
            for (b, other) in &block.coupling {
                reduced[(*a, *b)] -= weighted.dot(other);
            }
        }
    }
}

/// Returns the variance of a pixel in x or y. For random errors that are equal in both, the
/// middle distance is 1.177 standard deviations.
pub(crate) fn variance(fit: &Fit) -> f64 {
    (fit.pixel_error / 1.177).powi(2).max(1e-12)
}

/// Returns the covariance of the shared unknowns: how uncertain each number is after the fit,
/// and how the errors depend on each other. Unknowns that are held still get zero. So do
/// directions that no picture can show, such as the overall size. Outside facts count with their
/// `Pulls`.
pub(crate) fn covariance(fit: &Fit, seen: &Observations, options: &Options) -> DMatrix<f64> {
    inverse(fit, seen, options) * variance(fit)
}

/// Returns the covariance for pixels with a variance of one.
fn inverse(fit: &Fit, seen: &Observations, options: &Options) -> DMatrix<f64> {
    let normal = build(fit, seen, options);
    let mut reduced = normal.shared.clone();
    let mut unused = normal.gradient.clone();
    let inverses: Vec<_> = normal
        .points
        .iter()
        .map(|block| block.square.try_inverse())
        .collect();
    eliminate_points(&normal, &inverses, &mut reduced, &mut unused);
    // A held unknown has no error. Its huge entry is also removed because the eigenvalues below
    // are judged against the largest one, and the weak directions would then look like nothing.
    for index in 0..reduced.nrows() {
        if normal.shared[(index, index)] >= HOLD {
            reduced.row_mut(index).fill(0.0);
            reduced.column_mut(index).fill(0.0);
        }
    }
    let eigen = reduced.symmetric_eigen();
    let largest = eigen.eigenvalues.max();
    let inverted = eigen.eigenvalues.map(|value| {
        if value > 1e-11 * largest {
            1.0 / value
        } else {
            0.0
        }
    });
    &eigen.eigenvectors * DMatrix::from_diagonal(&inverted) * eigen.eigenvectors.transpose()
}

/// Returns how the shared unknowns change when the pictures are wrong in the ways of `shifts`:
/// one column for each. A shift gives the wrong part of a seen pixel, by track and pose.
pub(crate) fn changes_for(
    fit: &Fit,
    seen: &Observations,
    options: &Options,
    shifts: usize,
    shift: impl Fn(usize, usize, usize) -> Option<Vector2<f64>> + Sync,
) -> DMatrix<f64> {
    let size = fit.shared_size();
    let motions = Motions::with_slopes(fit, seen);
    let blocks = build(fit, seen, options).points;
    let tracks = used_tracks(fit, seen);
    let pulls = shared_out(&tracks, |&track| {
        let mut pull = DMatrix::zeros(size, shifts);
        let mut on_point = vec![Vector3::zeros(); shifts];
        let mut is_shifted = false;
        for pose in poses_of(seen, track) {
            for number in 0..shifts {
                let Some(shift) = shift(number, track, pose) else {
                    continue;
                };
                let Some(row) = row(fit, seen, &motions, track, pose, &mut vec![]) else {
                    continue;
                };
                is_shifted = true;
                let shift =
                    shift * options.weight(row.error.norm()) / seen.tracks[track].blur_at(pose);
                for (index, effect) in &row.shared {
                    pull[(*index, number)] += effect.dot(&shift);
                }
                on_point[number] += row.point.transpose() * shift;
            }
        }
        let inverse = blocks[track].square.try_inverse();
        if let Some(inverse) = inverse.filter(|_| is_shifted) {
            for (index, coupling) in &blocks[track].coupling {
                let weighted = inverse * coupling;
                for number in 0..shifts {
                    pull[(*index, number)] -= weighted.dot(&on_point[number]);
                }
            }
        }
        pull
    });
    let pull = pulls
        .into_iter()
        .fold(DMatrix::zeros(size, shifts), |sum, own| sum + own);
    inverse(fit, seen, options) * pull
}

/// How one point answers to changes of the shared unknowns.
pub(crate) struct PointFollows {
    /// The covariance that the point has of its own, when all shared unknowns are exact.
    pub own: Matrix3<f64>,
    /// The shift of the point for each unit of a shared unknown. Unknowns that do not matter for
    /// the point are not in the list.
    slopes: Vec<(usize, Vector3<f64>)>,
}

impl PointFollows {
    /// Returns the shift of the point for each unit of the shared unknown `index`.
    pub fn slope(&self, index: usize) -> Vector3<f64> {
        let own = self.slopes.iter().filter(|(other, _)| *other == index);
        own.map(|(_, slope)| slope).sum()
    }
}

/// Returns for each track how its point follows the shared unknowns to its best place. `None` for
/// a point that takes no part or whose place the pictures do not show.
pub(crate) fn point_follows(
    fit: &Fit,
    seen: &Observations,
    options: &Options,
) -> Vec<Option<PointFollows>> {
    let variance = variance(fit);
    let follows = |block: PointBlock| {
        let inverse = block.square.try_inverse()?;
        let slope = |(index, pull): &(usize, Vector3<f64>)| (*index, -(inverse * pull));
        Some(PointFollows {
            own: inverse * variance,
            slopes: block.coupling.iter().map(slope).collect(),
        })
    };
    let blocks = build(fit, seen, options).points;
    blocks.into_iter().map(follows).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        Structure, Track,
        init::{blank_fit, fine_options},
    };
    use mechanism::JointKind;
    use nalgebra::Point3;

    #[test]
    fn an_answer_does_not_look_better_by_leaving_points_out() {
        let structure = Structure {
            parent: vec![None],
            kinds: vec![JointKind::Rotating],
            drives: vec![vec![(0, 1.0)]],
            notes: vec![None],
            link_of_track: vec![Some(0); 4],
        };
        let seen = Observations {
            picture_sizes: vec![[1280.0, 720.0]],
            motors: vec![vec![0.0]; 3],
            tracks: vec![Track::new(0, vec![Some([641.0, 360.0]); 3]); 4],
        };
        let noise = 0.4;
        let mut all = blank_fit(&seen, &structure, 0.95, false, noise);
        all.points = vec![Some(Point3::new(0.0, 0.0, 1.0)); 4];
        let mut few = all.clone();
        few.points[1..].fill(None);
        let fine = fine_options(noise);
        assert!(total_cost(&few, &seen, &fine) < total_cost(&all, &seen, &fine));
        assert!(fair_cost(&few, &seen, &fine) > fair_cost(&all, &seen, &fine));
    }
}
