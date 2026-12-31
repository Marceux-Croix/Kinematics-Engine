//! Finds branches of the machine whose size and distance no picture shows.
//!
//! What goes in: an answer and the observations. What comes out: the joints of the loose branches.
//!
//! A branch is everything that hangs on one joint of the base, for example a finger of a hand. When
//! only one camera sees a branch, the branch can be twice as large and twice as far away, and every
//! picture stays exactly the same. Alone this does no harm, because the size of a whole machine is
//! free anyway. But two such branches do not show how they lie to each other. A second camera on
//! the same branch ends this freedom.

use crate::{Fit, Observations};

/// A camera sees a branch when the answer uses at least this many of its points there.
const FEWEST: usize = 4;

/// Returns for each joint whether it belongs to a loose branch. The branches that two cameras see
/// are the yardstick for the others. When there is none, the branch with the most points is.
pub(crate) fn loose_branches(fit: &Fit, seen: &Observations) -> Vec<bool> {
    let branch_of = branches(fit);
    let mut points = vec![vec![0; seen.picture_sizes.len()]; branch_of.len()];
    for (track, link) in fit.structure.link_of_track.iter().enumerate() {
        if let Some(link) = link.filter(|_| fit.uses(track)) {
            points[branch_of[link]][seen.tracks[track].camera] += 1;
        }
    }
    let is_firm = |branch: usize| points[branch].iter().filter(|&&n| n >= FEWEST).count() > 1;
    let all = || (0..branch_of.len()).filter(|&joint| branch_of[joint] == joint);
    let largest = all().rev().max_by_key(|&b| points[b].iter().sum::<usize>());
    let has_firm = all().any(is_firm);
    let is_loose = |branch: usize| match has_firm {
        true => !is_firm(branch),
        false => Some(branch) != largest,
    };
    branch_of.iter().map(|&branch| is_loose(branch)).collect()
}

/// Returns for each joint the first joint of its branch. Branches that a pin holds together are
/// one, because the pin ties their sizes. Branches on one motor are one too: the gears between them
/// touch, so the parts lie side by side.
fn branches(fit: &Fit) -> Vec<usize> {
    let joints = 0..fit.solved.len();
    let mut branch_of: Vec<usize> = joints.map(|j| fit.structure.chain(j)[0]).collect();
    let pinned = fit.pins.iter().filter_map(|pin| match pin.links {
        [Some(one), Some(other)] => Some([one, other]),
        _ => None,
    });
    let drives = &fit.structure.drives;
    let share_motor = |[one, other]: &[usize; 2]| {
        let mut own = drives[*one].iter();
        own.any(|(motor, _)| drives[*other].iter().any(|(m, _)| m == motor))
    };
    let pairs = (0..drives.len()).flat_map(|other| (0..other).map(move |one| [one, other]));
    for [one, other] in pinned.chain(pairs.filter(share_motor)) {
        let [kept, gone] = [branch_of[one], branch_of[other]];
        for branch in branch_of.iter_mut().filter(|branch| **branch == gone) {
            *branch = kept;
        }
    }
    branch_of
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Structure, Track, init::blank_fit};
    use mechanism::JointKind;
    use nalgebra::Point3;

    /// A machine with two joints on each of its branches. Camera 0 sees five points on each link,
    /// and camera 1 sees five on the links that are named.
    fn machine(branches: usize, second: &[usize]) -> (Fit, Observations) {
        let joints = 2 * branches;
        let first = (0..joints).map(|link| (0, link));
        let links: Vec<_> = first.chain(second.iter().map(|&link| (1, link))).collect();
        let tracks: Vec<_> = links.iter().flat_map(|&one| [one; 5]).collect();
        let seen = Observations {
            picture_sizes: vec![[1280.0, 720.0]; 2],
            motors: vec![vec![0.0; joints]; 2],
            tracks: tracks
                .iter()
                .map(|&(camera, _)| Track::new(camera, vec![Some([600.0, 300.0]); 2]))
                .collect(),
        };
        let structure = Structure {
            parent: (0..joints).map(|j| (j % 2 == 1).then(|| j - 1)).collect(),
            link_of_track: tracks.iter().map(|&(_, link)| Some(link)).collect(),
            kinds: vec![JointKind::Rotating; joints],
            drives: (0..joints).map(|motor| vec![(motor, 1.0)]).collect(),
            notes: vec![None; joints],
        };
        let mut fit = blank_fit(&seen, &structure, 0.95, false, 0.4);
        fit.solved.fill(true);
        fit.points.fill(Some(Point3::new(0.0, 0.0, 1.0)));
        (fit, seen)
    }

    #[test]
    fn one_camera_shows_only_one_branch() {
        let (mut fit, seen) = machine(2, &[]);
        fit.points[0] = None;
        assert_eq!(loose_branches(&fit, &seen), [true, true, false, false]);
    }

    #[test]
    fn an_arm_has_no_loose_branch() {
        let (fit, seen) = machine(1, &[]);
        assert_eq!(loose_branches(&fit, &seen), [false, false]);
    }

    #[test]
    fn parts_on_one_motor_are_one_branch() {
        let (mut fit, seen) = machine(2, &[]);
        fit.structure.drives[2] = vec![(0, -2.0)];
        assert_eq!(loose_branches(&fit, &seen), [false; 4]);
    }

    #[test]
    fn a_second_camera_ends_the_freedom_of_the_branches_that_it_sees() {
        let (fit, seen) = machine(3, &[1, 5]);
        let expected = [false, false, true, true, false, false];
        assert_eq!(loose_branches(&fit, &seen), expected);
    }

    #[test]
    fn a_size_that_no_picture_shows_changes_no_pixel() {
        // The reason for this check: a branch grows away from the camera, and its picture stays.
        let place = Point3::new(0.1, -0.05, 0.8);
        let pixel = |place: Point3<f64>| [place.x / place.z, place.y / place.z];
        let [a, b] = [pixel(place), pixel(place * 2.0)];
        assert!((a[0] - b[0]).abs() < 1e-12 && (a[1] - b[1]).abs() < 1e-12);
    }
}
