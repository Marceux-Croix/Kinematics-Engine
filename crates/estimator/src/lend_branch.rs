//! Settles each branch of a machine after two cameras were joined.
//!
//! Each camera learned every branch alone, and one of them can be wrong about a branch, for
//! example with a mirror image. The other camera's answer for that branch then explains
//! both: its axes stay, and the points of the wrong camera are placed anew on them.

use crate::{
    Fit, Observations, init::on_ray, parallel::side_by_side, residuals::Motions, solver::track_cost,
};
use nalgebra::Isometry3;

/// Pixel errors above this many times the noise count only in proportion.
const LIMIT: f64 = 8.0;
/// Sizes to try for a branch, because one camera cannot tell its size.
const SIZES: [f64; 9] = [0.6, 0.7, 0.8, 0.9, 1.0, 1.12, 1.25, 1.43, 1.67];
/// A point is tried at this many depths, from half to twice as far as the branch.
const DEPTHS: usize = 25;
/// A new answer for a branch must have an error this many times lower.
const CLEARLY_LOWER: f64 = 0.8;

/// `joined` has the axes of the cameras before `camera` and the points of all. `theirs` is
/// the same with the axes that `camera` learned.
pub(crate) fn settle_branches(
    mut joined: Fit,
    theirs: &Fit,
    seen: &Observations,
    camera: usize,
) -> Fit {
    let bases: Vec<usize> = (0..joined.screws.len())
        .filter(|&joint| joined.solved[joint] && joined.structure.parent[joint].is_none())
        .collect();
    if bases.len() < 2 || !joined.pins.is_empty() {
        return joined;
    }
    let better = side_by_side(&bases, |&base| {
        // The axes of one side stay, and the points of the other side are placed anew.
        let ours = lend(&joined, seen, base, 0, |own| own == camera);
        let theirs = lend(theirs, seen, base, camera, |own| own < camera);
        let limit = CLEARLY_LOWER * branch_cost(&joined, seen, base);
        [ours, theirs]
            .into_iter()
            .filter(|(cost, _)| *cost < limit)
            .min_by(|a, b| a.0.total_cmp(&b.0))
    });
    for (base, better) in bases.into_iter().zip(better) {
        if let Some((_, fit)) = better {
            joined = crate::best_branches::with_branch(&joined, &fit, base);
        }
    }
    joined
}

/// Keeps the axes of a branch that `lender` learned, in the size that suits the points of
/// the `borrowers` best. Returns the error of the branch too.
fn lend(
    fit: &Fit,
    seen: &Observations,
    base: usize,
    lender: usize,
    borrows: impl Fn(usize) -> bool,
) -> (f64, Fit) {
    let own = tracks_of(fit, base);
    let tries = SIZES.map(|size| {
        let mut trial = fit.clone();
        resize(&mut trial, base, &own, lender, size);
        let motions = Motions::new(&trial, seen);
        for &track in own.iter().filter(|&&t| borrows(seen.tracks[t].camera)) {
            place(&mut trial, seen, &motions, track, base);
        }
        (branch_cost(&trial, seen, base), trial)
    });
    tries
        .into_iter()
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .expect("there are sizes")
}

/// Makes a branch larger or smaller about a camera, which does not change its pictures.
fn resize(fit: &mut Fit, base: usize, own: &[usize], camera: usize, size: f64) {
    let eye = fit.to_camera[camera].inverse().translation;
    let to = |place: &mut nalgebra::Point3<f64>| {
        *place = (eye.vector + (place.coords - eye.vector) * size).into();
    };
    for joint in (0..fit.screws.len()).filter(|&j| fit.structure.chain(j)[0] == base) {
        to(&mut fit.screws[joint].through);
        if fit.screws[joint].slides() {
            fit.ratios[joint] *= size;
        }
    }
    for &track in own {
        if let Some(point) = &mut fit.points[track] {
            to(point);
        }
    }
}

/// Puts a point at the best depth on its line of sight.
fn place(fit: &mut Fit, seen: &Observations, motions: &Motions, track: usize, base: usize) {
    let camera = seen.tracks[track].camera;
    let Some(pixel) = seen.tracks[track].pixels[0] else {
        return;
    };
    let to_camera: Isometry3<f64> = fit.to_camera[camera];
    let middle = (to_camera * fit.screws[base].through).z;
    let mut best = (f64::INFINITY, fit.points[track]);
    for step in 0..DEPTHS {
        let depth = middle * 2.0_f64.powf(2.0 * step as f64 / (DEPTHS - 1) as f64 - 1.0);
        let point = to_camera.inverse() * on_ray(&fit.lenses[camera], pixel, depth);
        fit.points[track] = Some(point);
        let cost = track_cost(fit, seen, motions, track, LIMIT * fit.noise);
        if cost < best.0 {
            best = (cost, Some(point));
        }
    }
    fit.points[track] = best.1;
}

fn tracks_of(fit: &Fit, base: usize) -> Vec<usize> {
    let links = fit.structure.link_of_track.iter().enumerate();
    let on_branch = links.filter_map(|(track, link)| Some((track, (*link)?)));
    on_branch
        .filter(|(_, link)| fit.structure.chain(*link)[0] == base)
        .map(|(track, _)| track)
        .collect()
}

/// The error of all branches.
pub(crate) fn whole_cost(fit: &Fit, seen: &Observations) -> f64 {
    let bases = (0..fit.screws.len()).filter(|&joint| fit.structure.parent[joint].is_none());
    bases.map(|base| branch_cost(fit, seen, base)).sum()
}

fn branch_cost(fit: &Fit, seen: &Observations, base: usize) -> f64 {
    let motions = Motions::new(fit, seen);
    let own = tracks_of(fit, base).into_iter();
    own.filter(|&track| fit.points[track].is_some())
        .map(|track| track_cost(fit, seen, &motions, track, LIMIT * fit.noise))
        .sum()
}
