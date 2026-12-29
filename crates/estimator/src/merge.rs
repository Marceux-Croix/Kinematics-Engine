//! Makes one joint of two joints in a row that share an axis.
//!
//! Two motors on one joint are usually found from the paths of the points. When the paths
//! are short, or few points are seen, they first look like two joints with one motor each.
//! Two such joints move everything as one joint does, so the simpler machine is kept
//! unless the pictures clearly ask for two.

use crate::{
    Fit, Observations, Screw, Structure,
    parallel::side_by_side,
    solver::{Options, fair_cost, solve},
};
use nalgebra::Point3;

/// Axes that differ by less than this (radians, 6 degrees) may be one.
const SAME_WAY: f64 = 0.105;
/// Axes nearer than this share of the size of the machine may be one.
const NEAR: f64 = 0.03;
/// The same limits for two joints on one motor. A few points that slid can bend the axis of
/// their own joint, and two real parts with axes this close would hit each other.
const SAME_WAY_ON_ONE_MOTOR: f64 = 0.26;
const NEAR_ON_ONE_MOTOR: f64 = 0.06;
/// Two parts on one axis turn differently when their rates differ by more than this share.
const SAME_RATE: f64 = 0.1;
/// Two joints must win by this many squared standard deviations, and by this share of the
/// whole error.
const CLEAR_WIN: f64 = 12.0;
const CLEAR_SHARE: f64 = 0.005;
/// The search for the ratio between two motors: the first step, as a share, and how many.
const FIRST_STEP: f64 = 0.05;
const STEPS: usize = 8;

pub(crate) struct Merged {
    pub kept: usize,
    pub gone: usize,
    /// Movement of the drive that stays for each unit of the one that goes.
    pub rate: f64,
    /// The answer with one joint less.
    pub fit: Fit,
}

/// Joins the first pair of joints that the pictures do not tell apart.
pub(crate) fn merge_one(
    fit: &Fit,
    seen: &Observations,
    rough: &Options,
    fine: &Options,
) -> Option<Merged> {
    let before = fair_cost(fit, seen, fine);
    let noise = (fit.pixel_error / 1.177).powi(2);
    let limit = before + (CLEAR_WIN * noise).max(CLEAR_SHARE * before);
    pairs(fit).into_iter().find_map(|(kept, gone)| {
        let [one, other] = [kept, gone].map(|joint| fit.screws[joint]);
        let sense = one.direction.dot(&other.direction).signum();
        let rate = sense * fit.ratios[gone] / fit.ratios[kept];
        let at = |start: &Fit, rate: f64| {
            let seen = joined(seen, kept, gone, rate);
            let answer = solve(start.clone(), &seen, fine);
            (fair_cost(&answer, &seen, fine), rate, answer)
        };
        let start = without(fit, kept, gone);
        let start = solve(start, &joined(seen, kept, gone, rate), rough);
        let mut best = at(&start, rate);
        // The rate comes from two joints that were hard to see, so it is rough.
        let mut step = FIRST_STEP * rate;
        for _ in 0..STEPS {
            let tries = side_by_side(&[-step, step], |by| at(&best.2, best.1 + by));
            let better = tries.into_iter().find(|(cost, ..)| *cost < best.0);
            match better {
                Some(better) => best = better,
                None => step *= 0.4,
            }
        }
        let (cost, rate, mut answer) = best;
        answer.structure = join_structure(&fit.structure, kept, gone, rate);
        (cost < limit).then_some(Merged {
            kept,
            gone,
            rate,
            fit: answer,
        })
    })
}

/// Joints that carry one another, have different motors and nearly the same axis.
fn pairs(fit: &Fit) -> Vec<(usize, usize)> {
    let all = (0..fit.screws.len()).filter_map(|gone| Some((fit.structure.parent[gone]?, gone)));
    all.filter(|&(kept, gone)| {
        fit.solved[kept]
            && fit.solved[gone]
            && fit.structure.drives[kept] != fit.structure.drives[gone]
            && are_one_axis(
                &fit.screws[kept],
                &fit.screws[gone],
                &fit.points,
                SAME_WAY,
                NEAR,
            )
    })
    .collect()
}

/// Whether two joints on one motor turn alike about nearly the same axis. They are then one
/// part, and some of its points were followed badly.
pub(crate) fn move_alike(fit: &Fit, [one, other]: [usize; 2]) -> bool {
    let [a, b] = [one, other].map(|joint| &fit.screws[joint]);
    let own = a.direction.dot(&b.direction).signum() * fit.ratios[other];
    let is_carried = fit.structure.parent[other] == Some(one);
    let rates = [fit.ratios[one], own];
    is_one_rate(rates, is_carried)
        && are_one_axis(a, b, &fit.points, SAME_WAY_ON_ONE_MOTOR, NEAR_ON_ONE_MOTOR)
}

/// Whether two parts turn equally fast. A carried part also turns with the first one.
fn is_one_rate([first, own]: [f64; 2], is_carried: bool) -> bool {
    let whole = if is_carried { first + own } else { own };
    (whole - first).abs() < SAME_RATE * first.abs()
}

/// Whether the directions differ by less than `same_way`, in radians, and the lines by less
/// than the share `near` of the size of the machine.
fn are_one_axis(
    one: &Screw,
    other: &Screw,
    points: &[Option<Point3<f64>>],
    same_way: f64,
    near: f64,
) -> bool {
    let angle = one.direction.angle(&other.direction);
    if one.kind != other.kind || angle.min(std::f64::consts::PI - angle) > same_way {
        return false;
    }
    if one.slides() {
        return true;
    }
    let places: Vec<_> = points.iter().flatten().collect();
    let middle = places
        .iter()
        .map(|p| p.coords)
        .sum::<nalgebra::Vector3<f64>>();
    let middle = Point3::from(middle / places.len().max(1) as f64);
    let size = places
        .iter()
        .map(|p| (*p - middle).norm())
        .fold(0.0, f64::max);
    // The lines are compared where the machine is.
    let [a, b] = [one, other].map(|screw| screw.nearest_to(&middle).through);
    (a - b).norm() < near * size
}

/// The data with the movement of one joint added to another one.
pub(crate) fn joined(seen: &Observations, kept: usize, gone: usize, rate: f64) -> Observations {
    let mut seen = seen.clone();
    for pose in &mut seen.motors {
        pose[kept] += rate * pose[gone];
        pose.remove(gone);
    }
    seen
}

/// The structure with the motors and the points of one joint moved to another one.
pub(crate) fn join_structure(
    structure: &Structure,
    kept: usize,
    gone: usize,
    rate: f64,
) -> Structure {
    let mut next = structure.clone();
    let shares = next.drives[gone]
        .iter()
        .map(|(motor, share)| (*motor, share * rate));
    let shares: Vec<_> = shares.collect();
    next.drives[kept].extend(shares);
    next.drives[kept].sort_by_key(|(motor, _)| *motor);
    if next.parent[kept] == Some(gone) {
        next.parent[kept] = next.parent[gone];
    }
    next.parent.remove(gone);
    next.kinds.remove(gone);
    next.drives.remove(gone);
    let renamed = |joint: usize| match joint {
        joint if joint == gone => kept - usize::from(kept > gone),
        joint => joint - usize::from(joint > gone),
    };
    for joint in next
        .parent
        .iter_mut()
        .chain(&mut next.link_of_track)
        .flatten()
    {
        *joint = renamed(*joint);
    }
    next
}

/// The answer with the points of one joint moved to another one.
fn without(fit: &Fit, kept: usize, gone: usize) -> Fit {
    let mut next = Fit {
        structure: join_structure(&fit.structure, kept, gone, 1.0),
        covariance: None,
        ..fit.clone()
    };
    next.parallel.clear();
    next.screws.remove(gone);
    next.ratios.remove(gone);
    next.geared.remove(gone);
    next.solved.remove(gone);
    next.unclear_kind.remove(gone);
    next.rivals.remove(gone);
    next.disagreement.remove(gone);
    next
}

#[cfg(test)]
mod tests {
    use super::*;
    use mechanism::JointKind;
    use nalgebra::{Unit, Vector3};

    #[test]
    fn a_joint_leaves_its_motors_points_and_children_behind() {
        let structure = Structure {
            parent: vec![None, Some(0), Some(1), Some(2)],
            link_of_track: vec![Some(0), Some(1), None, Some(2), Some(3)],
            kinds: vec![JointKind::Rotating; 4],
            drives: (0..4).map(|motor| vec![(motor, 1.0)]).collect(),
            notes: vec![None; 4],
        };
        let next = join_structure(&structure, 1, 2, -0.5);
        assert_eq!(next.parent, [None, Some(0), Some(1)]);
        assert_eq!(
            next.link_of_track,
            [Some(0), Some(1), None, Some(1), Some(2)]
        );
        assert_eq!(next.drives[1], [(1, 1.0), (2, -0.5)]);
        assert_eq!(next.drives[2], [(3, 1.0)]);
        // In the other order, the joint that stays has the higher number.
        let next = join_structure(&structure, 2, 1, 1.0);
        assert_eq!(next.parent, [None, Some(0), Some(1)]);
        assert_eq!(
            next.link_of_track,
            [Some(0), Some(1), None, Some(1), Some(2)]
        );
    }

    #[test]
    fn parallel_axes_that_lie_apart_are_two() {
        let screw = |kind, x: f64, tilt: f64| Screw {
            kind,
            direction: Unit::new_normalize(Vector3::new(tilt, 0.0, 1.0)),
            through: Point3::new(x, 0.0, 0.0),
        };
        let points: Vec<_> = (0..10)
            .map(|n| Some(Point3::new(0.1 * n as f64, 0.0, 0.0)))
            .collect();
        let one = screw(JointKind::Rotating, 0.0, 0.0);
        assert!(!are_one_axis(
            &one,
            &screw(JointKind::Rotating, 0.2, 0.0),
            &points,
            SAME_WAY,
            NEAR
        ));
        assert!(!are_one_axis(
            &one,
            &screw(JointKind::Rotating, 0.0, 0.3),
            &points,
            SAME_WAY,
            NEAR
        ));
        assert!(are_one_axis(
            &one,
            &screw(JointKind::Rotating, 0.0, 0.01),
            &points,
            SAME_WAY,
            NEAR
        ));
        let slide = screw(JointKind::Sliding, 0.0, 0.0);
        assert!(are_one_axis(
            &slide,
            &screw(JointKind::Sliding, 0.4, 0.05),
            &points,
            SAME_WAY,
            NEAR
        ));
        assert!(!are_one_axis(&one, &slide, &points, SAME_WAY, NEAR));
    }

    #[test]
    fn a_part_that_turns_with_the_first_is_not_a_second_part() {
        assert!(is_one_rate([1.0, 0.95], false));
        assert!(!is_one_rate([1.0, -1.0], false));
        assert!(!is_one_rate([1.0, 0.5], false));
        assert!(is_one_rate([1.0, 0.02], true));
        assert!(!is_one_rate([1.0, 1.0], true));
    }
}
