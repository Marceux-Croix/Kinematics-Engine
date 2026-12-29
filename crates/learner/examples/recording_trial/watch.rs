//! Follows points through a recording, much as the learning routine does for a live machine.
//! One difference: it does not undo the drift of the picture, because a recording has no
//! safe first look at what stands still while the machine moves.

use crate::recording::Recording;
use estimator::{Observations, Track};
use vision::Tracker;

/// Pictures that the tracker gets in one move. The neural tracker looks at seven of them
/// and the first one together.
const MOVE: usize = 7;

/// The reference pose comes first in the answer, then the other poses in their order.
pub fn watch(recording: &Recording, tracker: &mut dyn Tracker) -> Observations {
    let reference = middle_pose(&recording.motors);
    let first = recording.picture(reference);
    let size = [first.width as f64, first.height as f64];
    let moving: Vec<_> = swings(&recording.motors, reference)
        .into_iter()
        .map(|pose| recording.picture(pose))
        .collect();
    let others: Vec<usize> = (0..recording.motors.len())
        .filter(|&pose| pose != reference)
        .collect();
    let mut tracks: Vec<Track> = tracker
        .start(first, &moving)
        .into_iter()
        .map(|place| Track::new(0, vec![Some(place)]))
        .collect();
    for track in &mut tracks {
        track.blur.push(1.0);
    }
    for poses in others.chunks(MOVE) {
        let pictures = poses.iter().map(|&pose| recording.picture(pose)).collect();
        for places in tracker.follow(pictures) {
            for (track, seen) in tracks.iter_mut().zip(places) {
                track.pixels.push(seen.map(|seen| seen.place));
                track.blur.push(seen.map_or(1.0, |seen| seen.blur));
            }
        }
    }
    let order = std::iter::once(reference).chain(others);
    Observations {
        picture_sizes: vec![size],
        motors: order.map(|pose| recording.motors[pose].clone()).collect(),
        tracks,
    }
}

/// The pose nearest to the usual position of every motor.
fn middle_pose(motors: &[Vec<f64>]) -> usize {
    let usual: Vec<f64> = (0..motors[0].len())
        .map(|motor| {
            let mut all: Vec<f64> = motors.iter().map(|pose| pose[motor]).collect();
            all.sort_by(f64::total_cmp);
            all[all.len() / 2]
        })
        .collect();
    let away = |pose: &Vec<f64>| {
        let pairs = pose.iter().zip(&usual);
        pairs.map(|(a, b)| (a - b).powi(2)).sum::<f64>()
    };
    let poses = 0..motors.len();
    poses
        .min_by(|&a, &b| away(&motors[a]).total_cmp(&away(&motors[b])))
        .expect("a recording has poses")
}

/// For each motor, the poses in which it stands farthest below and above the reference.
/// This is what tells the machine from the things behind it.
fn swings(motors: &[Vec<f64>], reference: usize) -> Vec<usize> {
    let by =
        |motor: usize| move |a: &usize, b: &usize| motors[*a][motor].total_cmp(&motors[*b][motor]);
    (0..motors[reference].len())
        .flat_map(|motor| {
            let poses = 0..motors.len();
            let below = poses.clone().min_by(by(motor));
            let above = poses.max_by(by(motor));
            [below, above].map(|pose| pose.expect("a recording has poses"))
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_reference_is_central_and_each_motor_swings_both_ways() {
        let motors = vec![
            vec![-1.0, 0.0],
            vec![0.0, 0.1],
            vec![1.0, -1.0],
            vec![0.1, 1.0],
        ];
        let reference = middle_pose(&motors);
        assert_eq!(reference, 1);
        assert_eq!(swings(&motors, reference), [0, 2, 2, 3]);
    }
}
