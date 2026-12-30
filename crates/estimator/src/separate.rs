//! Separates what each motor does to each point when several motors move at once.
//!
//! What goes in: observations in which motors may move together. What comes out: the same data,
//! with made poses in which only one motor moves. Close to the reference pose, the shift of a
//! point in the picture is a smooth sum: a share for each motor and a share for each pair of
//! motors. These shares are fitted for each point. The share of one motor then tells where the
//! point would be if only that motor had moved. The step is needed because the search for the
//! order of the joints uses single moves.

use crate::{Observations, Track};
use nalgebra::{DMatrix, DVector, Vector2};

/// With this many poses in which a motor moves alone, nothing has to be separated for it.
const ENOUGH: usize = 4;
/// The poses that are made for a motor, as shares of its largest move.
const PARTS: [f64; 6] = [-0.9, -0.6, -0.3, 0.3, 0.6, 0.9];
/// How far one motor usually shifts a point at its largest move, as a share of the picture
/// width.
const USUAL: f64 = 0.25;
/// The usual size of the squared and of the cubed term, as shares of the whole effect of the
/// motor.
const BENDS: [f64; 2] = [0.5, 0.25];
/// A motor moves a point when its effect is more than this many times the usual error of the
/// effect.
const CLEAR: f64 = 4.0;
/// A made place whose error is more than this many times the noise is not used.
const UNSURE: f64 = 8.0;
/// Rounds of the fit. After each one, wrong places count less.
const ROUNDS: usize = 6;

/// Returns the same data, with poses added for each motor that did not move alone often enough.
/// In an added pose every other motor stands at the reference. `noise` is the usual tracking
/// error in pixels.
pub(crate) fn with_single_moves(seen: &Observations, noise: f64) -> Observations {
    let mut result = seen.clone();
    let reach = largest_moves(seen);
    let mixed: Vec<usize> = (0..seen.motor_count())
        .filter(|&motor| reach[motor] > 0.0 && seen.poses_of_motor_alone(motor).len() < ENOUGH)
        .collect();
    if mixed.is_empty() {
        return result;
    }
    let features: Vec<DVector<f64>> = (0..seen.motors.len())
        .map(|pose| features(seen, pose, &reach))
        .collect();
    for &motor in &mixed {
        for part in PARTS {
            let mut pose = seen.motors[0].clone();
            pose[motor] += part * reach[motor];
            result.motors.push(pose);
        }
    }
    for track in &mut result.tracks {
        let width = seen.picture_sizes[track.camera][0];
        let effects = Effects::new(track, &features, reach.len(), width, noise);
        for &motor in &mixed {
            for part in PARTS {
                let place = effects.as_ref().and_then(|e| e.place(motor, part, noise));
                track.pixels.push(place);
            }
        }
    }
    result
}

/// Returns, for each motor, its largest distance from the reference pose.
pub(crate) fn largest_moves(seen: &Observations) -> Vec<f64> {
    let largest = |motor: usize| {
        let moves = (0..seen.motors.len()).map(|pose| seen.moved(pose, motor).abs());
        moves.fold(0.0, f64::max)
    };
    (0..seen.motor_count()).map(largest).collect()
}

/// Returns the terms of the smooth sum for a pose: three powers of the move of each motor, then
/// the product of the moves of each pair. Moves count as shares of the largest one, so the unit
/// of the motor does not matter.
fn features(seen: &Observations, pose: usize, reach: &[f64]) -> DVector<f64> {
    let share = |motor: usize| seen.moved(pose, motor) / reach[motor].max(f64::MIN_POSITIVE);
    let moves: Vec<f64> = (0..reach.len()).map(share).collect();
    let powers = moves.iter().flat_map(|u| [*u, u * u, u * u * u]);
    let pairs = (0..moves.len()).flat_map(|a| (0..a).map(move |b| (a, b)));
    let all: Vec<f64> = powers
        .chain(pairs.map(|(a, b)| moves[a] * moves[b]))
        .collect();
    DVector::from_vec(all)
}

/// The fitted shares of one point.
struct Effects {
    /// The pixel in the reference pose.
    start: [f64; 2],
    /// For each term, the shift in pixels (x, y).
    shifts: DMatrix<f64>,
    /// Covariance of the shifts (how uncertain they are), for one direction in the picture.
    spread: DMatrix<f64>,
}

impl Effects {
    /// Fits the shares of all motors to the places of one track. `features` holds the terms for
    /// each pose, and `width` is that of the picture. `None` when the point was not seen in the
    /// reference pose, or too seldom.
    fn new(
        track: &Track,
        features: &[DVector<f64>],
        motors: usize,
        width: f64,
        noise: f64,
    ) -> Option<Self> {
        let start = track.pixels[0]?;
        let seen: Vec<(&DVector<f64>, Vector2<f64>)> = (1..features.len())
            .filter_map(|pose| {
                let [x, y] = track.pixels[pose]?;
                Some((&features[pose], Vector2::new(x - start[0], y - start[1])))
            })
            .collect();
        if seen.len() < ENOUGH {
            return None;
        }
        let count = features[0].len();
        // At the start, every motor may move the point far.
        let mut sizes = vec![USUAL * width; motors];
        let mut weights = vec![1.0; seen.len()];
        let mut error = noise;
        let mut answer = None;
        for _ in 0..ROUNDS {
            let usual = usual_parts(&sizes, USUAL * width);
            let mut square = DMatrix::from_diagonal(&usual.map(|size| (error / size).powi(2)));
            let mut pull = DMatrix::zeros(count, 2);
            for ((feature, shift), weight) in seen.iter().zip(&weights) {
                square.syger(*weight, feature, feature, 1.0);
                pull.ger(*weight, feature, shift, 1.0);
            }
            square.fill_upper_triangle_with_lower_triangle();
            let inverse = square.cholesky()?.inverse();
            let shifts = &inverse * pull;
            let misses: Vec<f64> = seen
                .iter()
                .map(|(feature, shift)| (shifts.tr_mul(*feature) - shift).norm())
                .collect();
            error = usual_miss(&misses).max(noise);
            for (weight, miss) in weights.iter_mut().zip(&misses) {
                *weight = (2.0 * error / miss).min(1.0);
            }
            for (motor, size) in sizes.iter_mut().enumerate() {
                *size = shifts.row(3 * motor).norm() + 2.0 * error;
            }
            answer = Some(Self {
                start,
                shifts,
                spread: inverse * (error * error),
            });
        }
        answer
    }

    /// Returns the pixel where the point is when only `motor` has moved, by the share `part` of
    /// its largest move. `None` when the place is too uncertain. When the motor has no clear
    /// effect, the point stays at its start.
    fn place(&self, motor: usize, part: f64, noise: f64) -> Option<[f64; 2]> {
        let mut feature = DVector::zeros(self.spread.nrows());
        for (index, power) in [part, part * part, part * part * part]
            .into_iter()
            .enumerate()
        {
            feature[3 * motor + index] = power;
        }
        let shift = self.shifts.tr_mul(&feature);
        let error = (&self.spread * &feature).dot(&feature).sqrt();
        if error > UNSURE * noise {
            return None;
        }
        let shown = if self.is_clear(motor) { 1.0 } else { 0.0 };
        Some([
            self.start[0] + shown * shift[0],
            self.start[1] + shown * shift[1],
        ])
    }

    /// Returns whether the motor moves the point by more than the errors can explain.
    fn is_clear(&self, motor: usize) -> bool {
        let block = self.spread.view((3 * motor, 3 * motor), (3, 3));
        let shifts = self.shifts.rows(3 * motor, 3).into_owned();
        let Some(inverse) = block.into_owned().try_inverse() else {
            return false;
        };
        // Three terms in two directions: for pure noise, this sum of six squares is about 6.
        (shifts.transpose() * inverse * &shifts).trace() > 6.0 * CLEAR * CLEAR
    }
}

/// Returns how large each term usually is, from how far each motor shifts the point. The first
/// power gets `most` for every motor, so that it is hardly held back. For a pair it is the
/// smaller of the two shifts, because two motors together cannot add more than the weaker one
/// does alone.
fn usual_parts(sizes: &[f64], most: f64) -> DVector<f64> {
    let powers = sizes
        .iter()
        .flat_map(|size| [most, BENDS[0] * size, BENDS[1] * size]);
    let pairs = (0..sizes.len()).flat_map(|a| (0..a).map(move |b| sizes[a].min(sizes[b])));
    DVector::from_vec(powers.chain(pairs).collect())
}

/// Returns the standard deviation of the errors in one direction, from the middle of their
/// lengths.
fn usual_miss(misses: &[f64]) -> f64 {
    let mut sorted = misses.to_vec();
    sorted.sort_by(f64::total_cmp);
    sorted[sorted.len() / 2] / 1.177
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Motor 0 moves the point along x, motor 1 along y, and motor 2 not at all.
    fn seen(moves: impl Fn(usize) -> [f64; 3]) -> Observations {
        let motors: Vec<Vec<f64>> = (0..60)
            .map(|pose| if pose == 0 { [0.0; 3] } else { moves(pose) }.to_vec())
            .collect();
        let pixels = motors.iter().map(|q| {
            let (x, y) = (200.0 * q[0].sin(), 150.0 * q[1] + 40.0 * q[0] * q[1]);
            Some([300.0 + x, 200.0 + y])
        });
        Observations {
            picture_sizes: vec![[1280.0, 720.0]],
            tracks: vec![Track::new(0, pixels.collect())],
            motors,
        }
    }

    fn check(seen: &Observations) {
        let single = with_single_moves(seen, 0.3);
        for motor in 0..3 {
            let poses = single.poses_of_motor_alone(motor);
            let is_placed = |pose: &usize| single.tracks[0].pixels[*pose].is_some();
            let placed: Vec<usize> = poses.into_iter().filter(is_placed).collect();
            assert!(placed.len() >= ENOUGH);
            for pose in placed {
                let turn = single.moved(pose, motor);
                let truth = match motor {
                    0 => [200.0 * turn.sin(), 0.0],
                    1 => [0.0, 150.0 * turn],
                    _ => [0.0, 0.0],
                };
                let found = single.tracks[0].pixels[pose].unwrap();
                assert!((found[0] - 300.0 - truth[0]).abs() < 1.0, "{motor} {turn}");
                assert!((found[1] - 200.0 - truth[1]).abs() < 1.0, "{motor} {turn}");
            }
        }
    }

    #[test]
    fn motors_that_all_move_at_once_are_separated() {
        let wave = |pose: usize, step: f64| 0.4 * (step * pose as f64).sin();
        check(&seen(|pose| {
            [wave(pose, 1.0), wave(pose, 1.7), wave(pose, 2.9)]
        }));
    }

    #[test]
    fn a_little_sag_of_the_others_does_not_count_as_their_effect() {
        check(&seen(|pose| {
            let turn = 0.05 * ((pose / 3) % 19) as f64 - 0.45;
            std::array::from_fn(|motor| {
                if pose % 3 == motor {
                    turn
                } else {
                    0.01 + 0.01 * turn
                }
            })
        }));
    }

    #[test]
    fn data_with_single_moves_stay_as_they_are() {
        let seen =
            seen(|pose| std::array::from_fn(|motor| if pose % 3 == motor { 0.3 } else { 0.0 }));
        assert_eq!(with_single_moves(&seen, 0.3), seen);
    }
}
