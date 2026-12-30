//! Starts again from a usual lens when only one camera sees the machine.
//!
//! From far away, a long lens shows nearly the same as a usual lens close by, and a machine
//! shows nearly the same as its mirror image. A solution that has gone to a long lens cannot
//! come back in small steps, so it is solved again from a usual lens, as it is and mirrored.

use crate::{
    Fit, Observations,
    dolly::dolly,
    front::bring_to_front,
    mirror::mirrored,
    parallel::side_by_side,
    solver::{Options, fair_cost, solve},
};

/// Focal length of a usual webcam, as a multiple of the picture width.
pub(crate) const USUAL: f64 = 0.95;

/// Returns the best of up to three answers: the given one, the same solved again from a usual
/// lens, and its mirror image solved from a usual lens. With several cameras it returns the
/// answer unchanged, because their places already show the distance.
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
    let cost = |fit: &Fit| fair_cost(fit, seen, fine);
    let others = side_by_side(&starts, again);
    std::iter::once(fit)
        .chain(others)
        .min_by(|a, b| cost(a).total_cmp(&cost(b)))
        .expect("there is at least the answer itself")
}

/// Moves the machine along the line of sight to the distance at which a usual lens shows it in
/// the same size.
pub(crate) fn with_usual_lens(fit: &Fit) -> Fit {
    let lens = &fit.lenses[0];
    dolly(fit, USUAL * 2.0 * lens.center[0] / lens.focal)
}
