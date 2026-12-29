//! Starts again from a usual lens when one camera sees the arm from far away.
//!
//! From far away, a long lens at a large distance shows nearly the same as a usual lens
//! close by, and an arm shows nearly the same as its mirror image. A solution that has
//! gone to a long lens can then not come back on its own.

use crate::{
    Fit, Observations,
    front::bring_to_front,
    init::mean_depth,
    mirror::mirrored,
    parallel::side_by_side,
    solver::{Options, solve, total_cost},
};
use nalgebra::{Point3, Vector3};

/// Focal length of a usual webcam, as a multiple of the picture width.
const USUAL: f64 = 0.95;

/// The best of the answer, the answer from a usual lens, and its mirror image from a
/// usual lens. With several cameras, their places already fix the distance.
pub(crate) fn try_usual_lens(
    fit: Fit,
    seen: &Observations,
    rough: &Options,
    fine: &Options,
) -> Fit {
    if fit.lenses.len() != 1 {
        return fit;
    }
    let bases = (0..fit.screws.len()).filter(|&m| fit.solved[m]);
    let mut bases = bases.filter(|&m| fit.structure.parent[m].is_none());
    let twin = bases.try_fold(fit.clone(), |twin, base| mirrored(&twin, base));
    let starts: Vec<Fit> = [Some(&fit), twin.as_ref()]
        .into_iter()
        .flatten()
        .map(with_usual_lens)
        .collect();
    let again = |start: &Fit| {
        let mut near = solve(start.clone(), seen, rough);
        bring_to_front(&mut near, seen);
        solve(solve(near, seen, rough), seen, fine)
    };
    let cost = |fit: &Fit| total_cost(fit, seen, fine);
    let others = side_by_side(&starts, again);
    std::iter::once(fit)
        .chain(others)
        .min_by(|a, b| cost(a).total_cmp(&cost(b)))
        .expect("there is at least the answer itself")
}

/// Moves the arm along the line of sight to where a usual lens shows it in the same size.
fn with_usual_lens(fit: &Fit) -> Fit {
    let mut near = Fit {
        covariance: None,
        ..fit.clone()
    };
    let depth = mean_depth(fit);
    let lens = &mut near.lenses[0];
    let usual = USUAL * 2.0 * lens.center[0];
    let step = depth * (usual / lens.focal - 1.0);
    lens.focal = usual;
    // Each point keeps its line of sight at the middle depth, and its own relief.
    let place = |point: Point3<f64>| point + Vector3::z() * step;
    for point in near.points.iter_mut().flatten() {
        *point = place(*point);
    }
    for screw in &mut near.screws {
        screw.through = place(screw.through);
    }
    for pin in &mut near.pins {
        pin.axis.through = place(pin.axis.through);
    }
    near
}
