//! Makes one joint of two joints that follow each other and share an axis.
//!
//! What goes in: an answer. What comes out: the answer with one joint less, when the pictures
//! allow it. Two motors on one joint are usually found from the paths of the points (`drives`).
//! When the paths are short, or few points are seen, they first look like two joints with one
//! motor each. Two such joints move everything as one joint does, so the simpler machine is
//! kept unless the pictures clearly ask for two.

use crate::{
    Fit, Observations, Screw, Structure,
    parallel::side_by_side,
    solver::{Options, fair_cost, solve},
    wild_points::{usual_place, usual_size},
};
use nalgebra::Point3;

/// Axes that differ by less than this (radians, 6 degrees) may be one.
const SAME_WAY: f64 = 0.105;
/// Axes nearer than this share of the size of the machine may be one.
const NEAR: f64 = 0.03;
/// The limit for the angle between two joints on one motor (radians, 15 degrees). It is wider,
/// because a few points that slid can bend the axis of their own joint, and two real parts with
/// axes this close would hit each other.
const SAME_WAY_ON_ONE_MOTOR: f64 = 0.26;
/// The limit for the distance between two joints on one motor, as a share of the size of the
/// machine.
const NEAR_ON_ONE_MOTOR: f64 = 0.06;
/// Two parts on one axis turn differently when their speeds differ by at least this share.
const SAME_RATE: f64 = 0.1;
/// Two joints must be better than one by this many squared standard deviations of the pixel
/// error.
const CLEAR_WIN: f64 = 12.0;
/// Two joints must also be better by this share of the whole error.
const CLEAR_SHARE: f64 = 0.005;
/// The first step of the search for the ratio between two motors, as a share of the ratio.
const FIRST_STEP: f64 = 0.05;
/// Rounds of that search.
const STEPS: usize = 8;

/// The result when two joints became one.
pub(crate) struct Merged {
    /// The number of the joint that stays, before the other one is removed.
    pub kept: usize,
    /// The number of the joint that is removed.
    pub gone: usize,
    /// Movement of the drive that stays for each unit of the one that goes.
    pub rate: f64,
    /// The answer with one joint less.
    pub fit: Fit,
}

/// Joins the first pair of joints that the pictures do not tell apart. `None` when there is no
/// such pair.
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
        // The rate comes from two joints that were hard to see, so it is only rough and is
        // searched again.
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

/// Returns the pairs of joints that may be one: one carries the other, they have different
/// motors, and their axes are nearly the same. The carrier comes first.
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

/// Returns whether two joints on one motor turn equally fast about nearly the same axis. They
/// are then one part, and some of its points were followed badly.
pub(crate) fn move_alike(fit: &Fit, [one, other]: [usize; 2]) -> bool {
    let [a, b] = [one, other].map(|joint| &fit.screws[joint]);
    let own = a.direction.dot(&b.direction).signum() * fit.ratios[other];
    let is_carried = fit.structure.parent[other] == Some(one);
    let rates = [fit.ratios[one], own];
    is_one_rate(rates, is_carried)
        && are_one_axis(a, b, &fit.points, SAME_WAY_ON_ONE_MOTOR, NEAR_ON_ONE_MOTOR)
}

/// Returns whether two parts turn equally fast. `first` is the speed of the first part and
/// `own` that of the joint of the second. A carried part also turns with the part that carries
/// it.
fn is_one_rate([first, own]: [f64; 2], is_carried: bool) -> bool {
    let whole = if is_carried { first + own } else { own };
    (whole - first).abs() < SAME_RATE * first.abs()
}

/// Returns whether the directions differ by less than `same_way`, in radians, and the lines by
/// less than the share `near` of the size of the machine. For two sliding joints only the
/// directions count.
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
    let places: Vec<Point3<f64>> = points.iter().flatten().copied().collect();
    let (Some(middle), Some(size)) = (usual_place(&places), usual_size(&places)) else {
        return false;
    };
    // The distance between the lines is taken near the machine, because lines that are not
    // quite parallel are far apart elsewhere.
    let [a, b] = [one, other].map(|screw| screw.nearest_to(&middle).through);
    (a - b).norm() < near * size
}

/// Returns the data with the movement of one joint, times `rate`, added to another one. The
/// column of the joint `gone` is removed.
pub(crate) fn joined(seen: &Observations, kept: usize, gone: usize, rate: f64) -> Observations {
    let mut seen = seen.clone();
    for pose in &mut seen.motors {
        pose[kept] += rate * pose[gone];
        pose.remove(gone);
    }
    seen
}

/// Returns the structure with the motors, the points and the carried joints of `gone` moved to
/// `kept`. The joints after `gone` get a number that is lower by one.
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

/// Returns the answer with the points of the joint `gone` moved to `kept`. It is only a start
/// and must be solved again.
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
    next.too_small.remove(gone);
    next.loose.remove(gone);
    next.unexplained_pair.remove(gone);
    next.rivals.remove(gone);
    next.disagreement.remove(gone);
    // The other possible answers must use the same joint numbers as this one.
    for other in &mut next.others {
        *other = without(other, kept, gone);
    }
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
    fn the_other_answers_get_the_same_joint_numbers() {
        let structure = Structure {
            parent: vec![None, Some(0), Some(1), Some(2)],
            link_of_track: vec![Some(0), Some(1), Some(2), Some(3)],
            kinds: vec![JointKind::Rotating; 4],
            drives: (0..4).map(|motor| vec![(motor, 1.0)]).collect(),
            notes: vec![None; 4],
        };
        let seen = Observations {
            picture_sizes: vec![[640.0, 480.0]],
            motors: vec![vec![0.0; 4]],
            tracks: vec![crate::Track::new(0, vec![None]); 4],
        };
        let mut fit = crate::init::blank_fit(&seen, &structure, 1.0, false, 0.4);
        fit.others = vec![fit.clone()];
        let next = without(&fit, 1, 2);
        assert_eq!(
            next.structure.link_of_track,
            [Some(0), Some(1), Some(1), Some(2)]
        );
        assert_eq!(next.others[0].structure, next.structure);
        assert_eq!(next.others[0].screws.len(), 3);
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
