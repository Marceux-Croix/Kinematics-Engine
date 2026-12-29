//! Poses farther out than usual, for a machine that the usual poses do not explain.

use estimator::{Fit, Observations, most_telling};

/// The share of the widest turn that is enough for a motor that moves its part well.
pub(crate) const USUAL: f64 = 0.5;
/// A motor moves little when no point goes farther than this, as a share of the picture
/// width. The turn of a small part or a short slide shows its direction only on a long way.
const LITTLE: f64 = 0.02;

/// Most motors for one round. Each one takes about half a minute.
const MOST: usize = 3;

/// Motor positions that turn each motor in doubt alone, to each side: half as far as `widest`,
/// or as far as that when the motor moves its part only a little in the pictures. The one on which the possible answers disagree the most comes first. Without an answer, all
/// motors are in doubt.
pub(crate) fn wide_turns(
    answer: Option<&Fit>,
    seen: &Observations,
    noise: f64,
    rest: &[f64],
    widest: f64,
) -> Vec<Vec<f64>> {
    let motors = match answer {
        Some(fit) => fit.motors_in_doubt(),
        None => (0..rest.len()).collect(),
    };
    let mut turns: Vec<Vec<f64>> = motors
        .into_iter()
        .take(MOST)
        .map(|motor| (motor, widest * share_of(seen, motor)))
        .flat_map(|(motor, turn)| [(motor, turn), (motor, -turn)])
        .map(|(motor, turn)| {
            let mut pose = rest.to_vec();
            pose[motor] = seen.motors[0][motor] + turn;
            pose
        })
        .collect();
    if let Some(best) = answer.and_then(|fit| most_telling(fit, seen, noise, &turns)) {
        turns[..=best.index].rotate_right(1);
    }
    turns
}

/// How much of the widest turn a motor needs.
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
        let turn = |shift: f64| wide_turns(None, &seen(shift), 0.4, &[0.0], 2.4);
        assert_eq!(turn(10.0), [[2.4], [-2.4]]);
        assert_eq!(turn(60.0), [[1.2], [-1.2]]);
    }
}
