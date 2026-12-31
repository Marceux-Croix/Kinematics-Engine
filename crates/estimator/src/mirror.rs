//! Looks for a second answer, the mirror image, that explains the pictures nearly as well.
//!
//! What goes in: an answer. What comes out: the better one of the answer and its mirror images,
//! with a note on each joint for which both remain possible. A small part far from the camera
//! looks almost the same when near and far are swapped and its joints turn the other way. No
//! small step leads from one to the other. So both are solved and compared, and a wrong one is
//! not reported as certain.

use crate::{
    Fit, Observations, Screw,
    best_branches::with_branch,
    front::bring_to_front,
    init::place_missing_points,
    parallel::side_by_side,
    reassign::reassign,
    solver::{Options, fair_cost, solve, total_cost},
    split_view::cameras_disagree,
};
use nalgebra::{Point3, Unit, Vector3};

/// The better answer must win by this many squared standard deviations. A win of this size by
/// chance has odds of about 1 in 2000.
const CLEAR_WIN: f64 = 12.0;
/// Two answers for a joint are the same when its axes differ by less than this (radians, 3
/// degrees).
const SAME_AXIS: f64 = 0.05;

/// Takes a mirror image where it fits better. Sets `rivals` for each joint for which both
/// answers remain possible, and puts the other answers into `others`. `rough` and `options` are
/// the settings of the first and of the last solution.
pub(crate) fn settle_mirrors(
    mut fit: Fit,
    seen: &Observations,
    rough: &Options,
    options: &Options,
) -> Fit {
    let mut rivals = vec![None; fit.screws.len()];
    let mut open = vec![];
    let mut left: Vec<usize> = (0..fit.screws.len()).filter(|&m| fit.solved[m]).collect();
    // Branches do not carry each other, so each one is decided alone. The parts of a linkage
    // hang together and count as one branch.
    let base = |fit: &Fit, joint: usize| match fit.pins.is_empty() && fit.parallel.is_empty() {
        true => fit.structure.chain(joint)[0],
        false => 0,
    };
    // A twin is the answer with one joint and all that it carries swapped. All twins are solved
    // at the same time. When one wins, the later joints on its branch start again from the new
    // answer.
    while !left.is_empty() {
        let twins = side_by_side(&left, |&motor| twin_of(&fit, seen, motor, rough, options));
        let mut changed: Vec<usize> = vec![];
        let mut again = vec![];
        for (&motor, twin) in left.iter().zip(twins) {
            let own_base = base(&fit, motor);
            if changed.contains(&own_base) {
                again.push(motor);
                continue;
            }
            let Some(Twin { fit: twin, lead }) = twin else {
                continue;
            };
            let better = if lead < 0.0 { &twin } else { &fit };
            let other = if lead < 0.0 { &fit } else { &twin };
            let is_open = lead.abs() < CLEAR_WIN;
            let before = open.len();
            for joint in beyond(&fit, motor) {
                let turn = better.screws[joint]
                    .direction
                    .angle(&other.screws[joint].direction);
                if turn > SAME_AXIS {
                    rivals[joint] = is_open.then_some(turn);
                    if is_open && open.len() == before {
                        open.push(without_others(other));
                    }
                }
            }
            if lead < 0.0 {
                fit = match changed.is_empty() {
                    true => twin,
                    false => with_branch(&fit, &twin, own_base),
                };
                changed.push(own_base);
            }
        }
        if changed.len() > 1 {
            // The branches come from answers with slightly different cameras, so all are solved
            // together again.
            fit = solve(solve(fit, seen, rough), seen, options);
        }
        left = again;
    }
    fit.rivals = rivals;
    // This replaces what an earlier call found.
    fit.others = open;
    fit
}

/// An answer in which near and far are swapped for one part, solved again.
struct Twin {
    /// The swapped answer.
    fit: Fit,
    /// How much worse it is than the answer, in squared standard deviations. Negative when it
    /// is better.
    lead: f64,
}

/// Swaps near and far for a joint and what it carries, solves again, and compares. `None` when
/// there is no second answer.
fn twin_of(
    fit: &Fit,
    seen: &Observations,
    motor: usize,
    rough: &Options,
    options: &Options,
) -> Option<Twin> {
    let mut twin = mirrored(fit, motor)?;
    // When the cameras disagree on a branch, the points of one of them were dropped. In the
    // right image they fit again, so all points must judge both answers.
    let is_split = cameras_disagree(fit, seen, fit.structure.chain(motor)[0]);
    if is_split {
        place_missing_points(&mut twin, seen);
    } else if let Some(branch) = only_branch(fit, seen, motor) {
        // On a machine with branches, the points of one branch usually decide alone, which
        // takes much less time.
        let alone = settled(fit, twin.clone(), &branch, [rough, options], false);
        let turned = |joint: usize| {
            let [old, new] = [fit, &alone.fit].map(|fit| fit.screws[joint].direction);
            old.angle(&new)
        };
        if alone.lead > 2.0 * CLEAR_WIN {
            return Some(alone);
        }
        // The solution can also go back to where it came from. Then there is no second answer.
        if beyond(fit, motor)
            .into_iter()
            .all(|j| turned(j) < SAME_AXIS)
        {
            return None;
        }
    }
    Some(settled(fit, twin, seen, [rough, options], is_split))
}

/// Solves a swapped answer and compares it with the answer from which it comes. With `by_all`,
/// points that an answer dropped count too.
fn settled(
    fit: &Fit,
    twin: Fit,
    seen: &Observations,
    [rough, options]: [&Options; 2],
    by_all: bool,
) -> Twin {
    // The swapped start is rough, so points far off must first pull it into place.
    let mut twin = solve(twin, seen, rough);
    bring_to_front(&mut twin, seen);
    let mut twin = solve(solve(twin, seen, rough), seen, options);
    if by_all {
        reassign(&mut twin, seen, fit.noise);
        twin = solve(twin, seen, options);
    }
    let cost = if by_all { fair_cost } else { total_cost };
    let noise = (fit.pixel_error.min(twin.pixel_error) / 1.177).powi(2);
    let lead = (cost(&twin, seen, options) - cost(fit, seen, options)) / noise;
    Twin { fit: twin, lead }
}

/// Returns the data of one branch: the points on it, in the poses in which one of its joints
/// moves. `None` when the branch has most of the points of the machine, or when the machine has
/// closed rings.
pub(crate) fn only_branch(fit: &Fit, seen: &Observations, motor: usize) -> Option<Observations> {
    /// A branch with more than this share of the points saves no time.
    const MOST: f64 = 0.6;
    /// A joint that moved less than this stands still.
    const STILL: f64 = 2e-3;
    let base = |joint: usize| fit.structure.chain(joint)[0];
    let own_base = base(motor);
    let is_near = |track: usize| fit.structure.link_of_track[track].map(base) == Some(own_base);
    let used: Vec<usize> = (0..fit.points.len()).filter(|&t| fit.uses(t)).collect();
    let near = used.iter().filter(|&&track| is_near(track)).count();
    // The links of a closed ring can stand on several joints of the base, so no branch is
    // alone.
    if !fit.pins.is_empty() || near as f64 > MOST * used.len() as f64 {
        return None;
    }
    let joints: Vec<usize> = (0..fit.screws.len())
        .filter(|&joint| base(joint) == own_base)
        .collect();
    let moves = |pose: &usize| joints.iter().any(|&j| seen.moved(*pose, j).abs() > STILL);
    let mut branch = seen.only_poses((1..seen.motors.len()).filter(moves));
    for (index, track) in branch.tracks.iter_mut().enumerate() {
        if !is_near(index) {
            track.pixels.fill(None);
        }
    }
    Some(branch)
}

/// Returns the answer without its list of other answers, so that answers do not hold each
/// other.
pub(crate) fn without_others(fit: &Fit) -> Fit {
    Fit {
        others: vec![],
        ..fit.clone()
    }
}

/// Returns the joint and every solved joint that it carries. The parts of a linkage go
/// together, because pins or parallel axes tie them to each other.
fn beyond(fit: &Fit, motor: usize) -> Vec<usize> {
    let pins = fit.pins.iter().map(|pin| pin.links);
    let ties = pins.chain(fit.parallel.iter().map(|pair| pair.map(Some)));
    let mut heads = vec![motor];
    for [one, other] in ties {
        for (here, there) in [(one, other), (other, one)] {
            let carried = |joint: usize| {
                let chain = fit.structure.chain(joint);
                heads.iter().any(|head| chain.contains(head))
            };
            if here.is_some_and(carried)
                && let Some(there) = there
                && !carried(there)
            {
                heads.push(there);
            }
        }
    }
    (0..fit.screws.len())
        .filter(|&joint| {
            let chain = fit.structure.chain(joint);
            fit.solved[joint] && heads.iter().any(|head| chain.contains(head))
        })
        .collect()
}

/// Returns the answer with near and far swapped for the joint and all that it carries, or
/// `None` when no point is on these parts. It is only a start and must be solved again.
pub(crate) fn mirrored(fit: &Fit, motor: usize) -> Option<Fit> {
    let joints = beyond(fit, motor);
    let on_part = |track: usize| {
        fit.uses(track) && fit.structure.link_of_track[track].is_some_and(|m| joints.contains(&m))
    };
    let tracks: Vec<usize> = (0..fit.points.len()).filter(|&t| on_part(t)).collect();
    let places: Vec<Point3<f64>> = tracks.iter().filter_map(|&t| fit.points[t]).collect();
    if places.is_empty() {
        return None;
    }
    let middle = places.iter().map(|p| p.coords).sum::<Vector3<f64>>() / places.len() as f64;
    let sight = middle.normalize();
    // Each point keeps its line of sight from the first camera, so the reference picture of
    // that camera does not change.
    let swap = |point: Point3<f64>| {
        let depth = point.coords.dot(&sight);
        point * ((2.0 * middle.norm() - depth) / depth)
    };
    let mut twin = Fit {
        covariance: None,
        ..fit.clone()
    };
    for &track in &tracks {
        twin.points[track] = fit.points[track].map(swap);
    }
    let flipped = |screw: &Screw| {
        let screw = screw.nearest_to(&middle.into());
        let along = sight * screw.direction.dot(&sight);
        let turned = along * 2.0 - screw.direction.into_inner();
        // A mirror reverses the sense of a turn, but not that of a slide.
        let turned = if screw.slides() { -turned } else { turned };
        Screw {
            direction: Unit::new_normalize(turned),
            through: swap(screw.through),
            ..screw
        }
    };
    for &joint in &joints {
        twin.screws[joint] = flipped(&fit.screws[joint]);
    }
    for pin in &mut twin.pins {
        if pin.links.iter().flatten().any(|link| joints.contains(link)) {
            pin.axis = flipped(&pin.axis);
        }
    }
    Some(twin)
}
