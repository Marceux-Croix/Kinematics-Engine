//! Robust damped least squares (Levenberg-Marquardt). Each point touches only
//! its own three unknowns, so points are eliminated first and the shared
//! unknowns are solved from a small dense system (the Schur complement).

use crate::{
    Fit, Observations, Screw,
    model::{CAMERA_SIZE, LENS_SIZE, SCREW_SIZE},
    parallel::on_free_processors,
    residuals::{Motions, error, row},
    sums::{PointBlock, Sums},
};
use nalgebra::{DMatrix, DVector, Matrix3, Vector2, Vector3};

pub(crate) struct Options {
    pub iterations: usize,
    /// The search ends when a step lowers the cost by less than this share.
    pub enough: f64,
    /// Pixel errors above this pull with constant force instead of growing force.
    pub robust: f64,
    /// Points far off lose their pull altogether. Only an answer that is nearly right
    /// can tell which points these are.
    pub fades: bool,
    /// Prior strength on the lens, which few pictures can determine.
    pub lens_prior: f64,
    /// Prior strength on gear ratios, toward one to one.
    pub gear_prior: f64,
    pub free: Free,
}

impl Options {
    pub(crate) fn loss(&self, error: f64) -> f64 {
        if self.fades {
            self.robust.powi(2) * (error / self.robust).powi(2).ln_1p()
        } else {
            huber(error, self.robust)
        }
    }

    /// Pull of a point, compared with plain least squares.
    fn weight(&self, error: f64) -> f64 {
        if self.fades {
            1.0 / (1.0 + (error / self.robust).powi(2))
        } else {
            (self.robust / error).min(1.0)
        }
    }
}

#[derive(Clone, Copy, PartialEq)]
pub(crate) enum Free {
    Everything,
    EverythingButLenses,
    /// One joint axis, with the points held in place.
    Screw(usize),
    /// One joint axis and the points, with the cameras and the other joints held.
    ScrewAndPoints(usize),
}

/// Added to an unknown to hold it still.
const HOLD: f64 = 1e15;

/// Focal lengths of webcams, as multiples of the picture width: views from 90 to 35
/// degrees. Nothing is preferred inside this range.
const FOCAL_RANGE: [f64; 2] = [0.5, 1.6];
/// How much stronger than the usual lens prior the pull back into the range is. Clear
/// data can still win, for a camera of another kind.
const FOCAL_PULL: f64 = 2000.0;

/// The usual range of the first number for distortion. The errors of followed points are not
/// random, and they can look like a strongly bent picture: without a limit the lens took
/// them up, and the whole machine bent with it. See `docs/trials/lens-hold.md`.
const USUAL_BEND: f64 = 0.1;
/// How much stronger than the usual lens prior the pull back into that range is.
const BEND_PULL: f64 = 1e5;
/// The same for the second number, which is held at zero. The points on a machine do not show
/// it apart from the first one.
const SECOND_PULL: f64 = 1e6;

/// The pull on each number for distortion, and how far the number is from where it may be.
fn bend_excess(radial: [f64; 2]) -> [(f64, f64); 2] {
    let first = radial[0] - radial[0].clamp(-USUAL_BEND, USUAL_BEND);
    [(BEND_PULL, first), (SECOND_PULL, radial[1])]
}

/// How far a focal length is outside the usual range, as a logarithm.
pub(crate) fn focal_excess(fit: &Fit, camera: usize) -> f64 {
    let lens = &fit.lenses[camera];
    let share = lens.focal / (2.0 * lens.center[0]);
    (share / share.clamp(FOCAL_RANGE[0], FOCAL_RANGE[1])).ln()
}

/// The parts of a linkage turn about parallel axes, which hardly show the lens when the camera
/// looks along them. Such a lens is drawn to that of a usual webcam: a view of 55 degrees, and
/// two thirds of all webcams between 43 and 68. The pull is weak, because the errors of a part
/// are alike in many tracks and pictures. In real tracks, seven of them counted as one.
const USUAL_FOCAL: f64 = 0.95;
const USUAL_PULL: f64 = 8.0;

/// How far the lens is from a usual one, as a logarithm, where that counts.
fn focal_from_usual(fit: &Fit, camera: usize) -> f64 {
    let lens = &fit.lenses[camera];
    match fit.moves_several_parts() {
        true => (lens.focal / (2.0 * lens.center[0]) / USUAL_FOCAL).ln(),
        false => 0.0,
    }
}

pub(crate) const PENALTY_BEHIND: f64 = 1e4;
/// How strongly loops must close: a pin that is apart by a thousandth of its distance from
/// the camera costs as much as an error of three pixels.
const CLOSE_PULL: f64 = 9e6;
/// How strongly tied axes stay parallel: one degree costs as much as an error of 30 pixels.
const TIE_PULL: f64 = 3e6;

struct Normal {
    shared: DMatrix<f64>,
    gradient: DVector<f64>,
    points: Vec<PointBlock>,
}

pub(crate) fn solve(mut fit: Fit, seen: &Observations, options: &Options) -> Fit {
    let mut cost = total_cost(&fit, seen, options);
    let mut damping = 1e-3;
    for _ in 0..options.iterations {
        let normal = build(&fit, seen, options);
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

fn used_tracks(fit: &Fit, seen: &Observations) -> Vec<usize> {
    let tracks = 0..seen.tracks.len();
    tracks.filter(|&track| fit.uses(track)).collect()
}

/// The poses at which a track was seen.
fn poses_of(seen: &Observations, track: usize) -> impl Iterator<Item = usize> {
    let pixels = seen.tracks[track].pixels.iter().enumerate();
    pixels.filter_map(|(pose, pixel)| pixel.map(|_| pose))
}

pub(crate) fn total_cost(fit: &Fit, seen: &Observations, options: &Options) -> f64 {
    let motions = Motions::new(fit, seen);
    let losses = on_free_processors(&used_tracks(fit, seen), |&track| {
        let loss = |pose| match error(fit, seen, &motions, track, pose) {
            Some(error) => options.loss(error.norm()),
            None => PENALTY_BEHIND,
        };
        poses_of(seen, track).map(loss).collect::<Vec<f64>>()
    });
    // Always summed in the same order, so that the result does not depend on the threads.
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
    pixels + lenses + bends + views + gears + CLOSE_PULL * loops + TIE_PULL * ties
}

/// The cost for comparing two answers. A point on the arm that an answer leaves
/// out costs as much as a point that it explains badly, so that no answer looks
/// better by throwing evidence away.
pub(crate) fn fair_cost(fit: &Fit, seen: &Observations, options: &Options) -> f64 {
    let left_out = (0..seen.tracks.len())
        .filter(|&track| fit.structure.link_of_track[track].is_some() && !fit.uses(track));
    let sightings: usize = left_out
        .map(|track| seen.tracks[track].pixels.iter().flatten().count())
        .sum();
    total_cost(fit, seen, options) + sightings as f64 * options.loss(3.0 * options.robust)
}

/// Zero when the axes of two joints are parallel at the reference pose.
fn across(fit: &Fit, [one, other]: [usize; 2]) -> Vector3<f64> {
    fit.screws[one]
        .direction
        .cross(&fit.screws[other].direction)
}

/// Adds the pull of the tied axes.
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

pub(crate) fn huber(error: f64, limit: f64) -> f64 {
    if error <= limit {
        error * error
    } else {
        limit * (2.0 * error - limit)
    }
}

/// Errors of one track in pixels, over the poses where it was seen.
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

fn build(fit: &Fit, seen: &Observations, options: &Options) -> Normal {
    let size = fit.shared_size();
    let motions = Motions::with_slopes(fit, seen);
    let mut normal = Normal {
        shared: DMatrix::zeros(size, size),
        gradient: DVector::zeros(size),
        points: vec![PointBlock::empty(); seen.tracks.len()],
    };
    let tracks = used_tracks(fit, seen);
    let sums = on_free_processors(&tracks, |&track| {
        let mut sums: Vec<Sums> = vec![];
        for pose in 0..seen.motors.len() {
            let Some(row) = row(fit, seen, &motions, track, pose) else {
                continue;
            };
            if !sums.last().is_some_and(|last| last.fits(&row)) {
                sums.push(Sums::for_row(&row));
            }
            let last = sums.last_mut().expect("one was just added");
            last.add(&row, options.weight(row.error.norm()));
        }
        sums
    });
    // Always in the same order, so that the result does not depend on the threads.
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
    if fit.moves_several_parts() {
        // No picture shows how far a second camera is shifted along parallel axes. Without a
        // little inertia, rounding errors carry it far away.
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
    fn take(&mut self, sums: &Sums, track: usize) {
        sums.spread(
            &mut self.shared,
            &mut self.gradient,
            &mut self.points[track],
        );
    }
}

type Step = (DVector<f64>, Vec<Option<Vector3<f64>>>);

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

/// Covariance of the shared unknowns that are free. Directions that no picture can determine,
/// such as overall size, are left out of the inverse.
pub(crate) fn covariance(fit: &Fit, seen: &Observations, options: &Options) -> DMatrix<f64> {
    let normal = build(fit, seen, options);
    let mut reduced = normal.shared.clone();
    let mut unused = normal.gradient.clone();
    let inverses: Vec<_> = normal
        .points
        .iter()
        .map(|block| block.square.try_inverse())
        .collect();
    eliminate_points(&normal, &inverses, &mut reduced, &mut unused);
    // A median distance of a round 2D error is 1.177 standard deviations.
    let variance = (fit.pixel_error / 1.177).powi(2).max(1e-12);
    // A held unknown has no error. Its huge entry must also not make the weak
    // directions look like nothing.
    for index in 0..reduced.nrows() {
        if normal.shared[(index, index)] >= HOLD {
            reduced.row_mut(index).fill(0.0);
            reduced.column_mut(index).fill(0.0);
        }
    }
    let eigen = reduced.symmetric_eigen();
    let largest = eigen.eigenvalues.max();
    let inverse = eigen.eigenvalues.map(|value| {
        if value > 1e-11 * largest {
            variance / value
        } else {
            0.0
        }
    });
    &eigen.eigenvectors * DMatrix::from_diagonal(&inverse) * eigen.eigenvectors.transpose()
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
