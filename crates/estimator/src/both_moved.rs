//! Checks an answer in the poses in which two neighboring joints moved together.
//!
//! What goes in: an answer and the observations. What comes out: for each joint, the usual error of
//! the points beyond it in the poses in which its motor and that of the joint that carries it both
//! moved. Two joints in the wrong order explain every pose in which only one of them moved. Only the
//! few poses in which both moved show the fault. Among all poses these look like chance errors, so
//! they are looked at alone.

use crate::{
    Fit, Observations,
    residuals::{Motions, error},
};

/// A joint has moved when it stands at least this far from the reference pose, in radians.
const MOVED: f64 = 0.15;
/// A larger middle error than this many times the usual tracking error is not explained.
const LIMIT: f64 = 2.7;
/// Fewer sightings than this say nothing.
const FEWEST: usize = 20;

/// Returns for each joint whether it and a neighbor are not explained where both moved. `noise` is the
/// usual tracking error in pixels.
pub(crate) fn unexplained_pairs(fit: &Fit, seen: &Observations, noise: f64) -> Vec<bool> {
    let mut marked = vec![false; fit.solved.len()];
    for (joint, error) in errors_when_both_moved(fit, seen).into_iter().enumerate() {
        if error.is_some_and(|error| error > LIMIT * noise) {
            marked[joint] = true;
            if let Some(carrier) = fit.structure.parent[joint] {
                marked[carrier] = true;
            }
        }
    }
    marked
}

/// Returns for each joint the middle error in pixels, as in the calculation, of the points beyond it
/// where the joint and its carrier both moved. `None` without a carrier or enough sightings. `seen`
/// has one column of movements for each joint.
fn errors_when_both_moved(fit: &Fit, seen: &Observations) -> Vec<Option<f64>> {
    let motions = Motions::new(fit, seen);
    let of = |joint: usize| -> Option<f64> {
        let carrier = fit.structure.parent[joint]?;
        let both = |pose: &usize| {
            [joint, carrier]
                .iter()
                .all(|&j| (seen.motors[*pose][j] - seen.motors[0][j]).abs() >= MOVED)
        };
        let poses: Vec<usize> = (0..seen.motors.len()).filter(both).collect();
        let is_beyond = |link: Option<usize>| {
            link.is_some_and(|link| fit.structure.chain(link).contains(&joint))
        };
        let links = fit.structure.link_of_track.iter().enumerate();
        let tracks = links.filter(|(track, link)| is_beyond(**link) && fit.uses(*track));
        let mut errors: Vec<f64> = tracks
            .flat_map(|(track, _)| {
                let (motions, poses) = (&motions, &poses);
                poses
                    .iter()
                    .filter_map(move |&pose| error(fit, seen, motions, track, pose))
            })
            .map(|error| error.norm())
            .collect();
        if errors.len() < FEWEST {
            return None;
        }
        errors.sort_by(f64::total_cmp);
        Some(errors[errors.len() / 2])
    };
    (0..fit.solved.len())
        .map(|joint| fit.solved[joint].then(|| of(joint)).flatten())
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_arm::{JOINTS, arm, pictures};

    const NOISE: f64 = 0.4;

    fn solved_arm() -> Fit {
        let mut fit = arm();
        fit.solved = vec![true; JOINTS];
        fit
    }

    /// The same arm with joint 3 before joint 2, and only the points beyond both.
    fn in_wrong_order(mut fit: Fit) -> Fit {
        fit.structure.parent = vec![None, Some(0), Some(3), Some(1), Some(2)];
        for point in &mut fit.points[8 * 2..8 * 4] {
            *point = None;
        }
        fit
    }

    #[test]
    fn a_right_answer_is_explained_where_both_moved() {
        let fit = solved_arm();
        let seen = pictures(&fit, |track, _| [0.5 * (track as f64).sin(), 0.3]);
        assert_eq!(unexplained_pairs(&fit, &seen, NOISE), [false; JOINTS]);
    }

    #[test]
    fn two_joints_in_the_wrong_order_are_both_marked() {
        let right = solved_arm();
        let seen = pictures(&right, |_, _| [0.0, 0.0]);
        let marked = unexplained_pairs(&in_wrong_order(right), &seen, NOISE);
        assert!(marked[2] && marked[3], "{marked:?}");
    }

    #[test]
    fn poses_in_which_one_joint_moved_do_not_show_the_order() {
        let right = solved_arm();
        let mut seen = pictures(&right, |_, _| [0.0, 0.0]);
        let wrong = in_wrong_order(right);
        let keep = |pose: usize| {
            let far = |joint: usize| seen.motors[pose][joint].abs() >= MOVED;
            pose == 0 || (1..JOINTS).all(|joint| !(far(joint) && far(joint - 1)))
        };
        let kept: Vec<bool> = (0..seen.motors.len()).map(keep).collect();
        let mut of_pose = kept.iter();
        seen.motors.retain(|_| *of_pose.next().unwrap());
        for track in &mut seen.tracks {
            let mut of_pose = kept.iter();
            track.pixels.retain(|_| *of_pose.next().unwrap());
        }
        assert_eq!(unexplained_pairs(&wrong, &seen, NOISE), [false; JOINTS]);
    }

    #[test]
    fn a_joint_without_a_carrier_says_nothing() {
        let fit = solved_arm();
        let seen = pictures(&fit, |_, _| [9.0, 9.0]);
        assert_eq!(errors_when_both_moved(&fit, &seen)[0], None);
    }
}
