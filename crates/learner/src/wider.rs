//! Poses farther out than usual, for a machine that the usual poses do not explain.

use estimator::{Fit, Observations, Structure, best_for_motor, find_structure, most_telling};
use std::{
    borrow::Cow,
    collections::{BTreeMap, BTreeSet},
};

/// The share of the widest turn that is enough for a motor that moves its part well.
pub(crate) const USUAL: f64 = 0.5;
/// A motor moves little when no point goes farther than this, as a share of the picture
/// width. The turn of a small part or a short slide shows its direction only on a long way.
const LITTLE: f64 = 0.02;

/// Most motors for one round. Each one takes about half a minute.
const MOST: usize = 3;

/// Motor positions that turn each motor in doubt alone, to each side: half as far as `widest`,
/// or as far as that when the motor moves its part only a little in the pictures. Meanwhile the
/// other motors stand as in one of the `rests`, the one that shows the joint the best. The one on
/// which the possible answers disagree the most comes first. Without an answer, all motors are
/// in doubt. On a machine with branches, parts that go far hide behind each other, so there
/// only motors that move little go farther.
pub(crate) fn wide_turns(
    answer: Option<&Fit>,
    seen: &Observations,
    noise: f64,
    rests: &[Vec<f64>],
    widest: f64,
) -> Vec<Vec<f64>> {
    let motors = match answer {
        Some(fit) => fit.motors_in_doubt(),
        None => (0..seen.motor_count()).collect(),
    };
    let own = answer.map(|fit| Cow::Borrowed(&fit.structure));
    let structure = own.unwrap_or_else(|| Cow::Owned(find_structure(seen, noise)));
    let mut turns: Vec<Vec<f64>> = motors
        .into_iter()
        .filter_map(|motor| Some((motor, way_out(&structure, seen, motor)?)))
        .take(MOST)
        .map(|(motor, share)| (motor, widest * share))
        .flat_map(|(motor, turn)| {
            let turned = |turn: f64| {
                let at = |rest: &Vec<f64>| {
                    let mut pose = rest.clone();
                    pose[motor] = seen.motors[0][motor] + turn;
                    pose
                };
                rests.iter().map(at).collect::<Vec<_>>()
            };
            let ways = [turned(turn), turned(-turn)];
            let best = answer
                .filter(|_| rests.len() > 1)
                .and_then(|fit| best_for_motor(fit, seen, noise, motor, &ways[0]));
            ways.map(|mut way| way.swap_remove(best.unwrap_or(0)))
        })
        .collect();
    if let Some(best) = answer.and_then(|fit| most_telling(fit, seen, noise, &turns)) {
        turns[..=best.index].rotate_right(1);
    }
    turns
}

/// How much of the widest turn a motor needs. `None` when it should not go farther than usual,
/// because the machine has branches and the motor moves its part well.
pub(crate) fn way_out(structure: &Structure, seen: &Observations, motor: usize) -> Option<f64> {
    let share = share_of(seen, motor);
    (share > USUAL || !has_branches(structure)).then_some(share)
}

/// Whether several chains of two or more joints start at the base, each with motors of its own.
/// The parts of a linkage share a motor, and a single joint can be misplaced for a while.
fn has_branches(structure: &Structure) -> bool {
    let mut chains: BTreeMap<usize, BTreeSet<usize>> = BTreeMap::new();
    for (joint, drives) in structure.drives.iter().enumerate() {
        let base = structure.chain(joint)[0];
        let motors = drives.iter().map(|(motor, _)| *motor);
        chains.entry(base).or_default().extend(motors);
    }
    chains.values().filter(|motors| motors.len() > 1).count() > 1
}

/// The share of the widest turn that shows a motor well.
fn share_of(seen: &Observations, motor: usize) -> f64 {
    let poses = seen.poses_of_motor_alone(motor);
    let ways = seen.tracks.iter().filter_map(|track| {
        let [x, y] = track.pixels[0]?;
        let width = seen.picture_sizes[track.camera][0];
        let shifts = poses.iter().filter_map(|&pose| {
            let [a, b] = track.pixels[pose]?;
            Some((a - x).hypot(b - y) / width)
        });
        shifts.max_by(f64::total_cmp)
    });
    let mut ways: Vec<f64> = ways.collect();
    ways.sort_by(f64::total_cmp);
    // The few points that go the farthest may have slipped.
    let far = ways.len().checked_sub(1 + ways.len() / 50);
    match far.map(|index| ways[index]) {
        Some(way) if way < LITTLE => 1.0,
        _ => USUAL,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use estimator::Track;

    /// One motor that shifts every point by this many pixels at its farthest pose.
    fn seen(shift: f64) -> Observations {
        let turns = [0.0, 0.2, 0.45, -0.2, -0.45];
        let pixels = turns.map(|turn| Some([300.0 + shift * turn / 0.45, 200.0]));
        Observations {
            picture_sizes: vec![[1280.0, 720.0]],
            motors: turns.map(|turn| vec![turn]).to_vec(),
            tracks: vec![Track::new(0, pixels.to_vec()); 5],
        }
    }

    #[test]
    fn a_motor_that_moves_little_goes_the_whole_way() {
        let turn = |shift: f64| wide_turns(None, &seen(shift), 0.4, &[vec![0.0]], 2.4);
        assert_eq!(turn(10.0), [[2.4], [-2.4]]);
        assert_eq!(turn(60.0), [[1.2], [-1.2]]);
    }

    #[test]
    fn fingers_are_branches_and_a_linkage_or_a_misplaced_joint_is_not() {
        let machine = |parent: &[Option<usize>], motors: &[usize]| Structure {
            parent: parent.to_vec(),
            link_of_track: vec![],
            drives: motors.iter().map(|&motor| vec![(motor, 1.0)]).collect(),
            kinds: vec![mechanism::JointKind::Rotating; parent.len()],
            notes: vec![None; parent.len()],
        };
        let two_fingers = [None, Some(0), None, Some(2)];
        assert!(has_branches(&machine(&two_fingers, &[0, 1, 2, 3])));
        assert!(!has_branches(&machine(&two_fingers, &[0, 0, 0, 0])));
        assert!(!has_branches(&machine(&[None, Some(0), None], &[0, 1, 2])));
    }
}
