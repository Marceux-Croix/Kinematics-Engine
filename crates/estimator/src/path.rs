//! Tells a point that a motor moves from one that only seems to move.

use nalgebra::{Matrix2, Vector2};

/// A point has moved when it is this many times the noise away from its start.
const MOVED: f64 = 4.0;
/// With fewer sightings, a path cannot be told from noise.
const FEWEST: usize = 4;
/// The usual distance from the path, as a share of its length, that is still a path.
const LOOSE: f64 = 0.25;

/// `path` holds the turn of the motor and the shift of the point in the picture. A
/// point on the arm shifts smoothly with the turn. One that slipped or was hidden for a
/// while does not, and then the answer is `None`.
pub(crate) fn moves_along(path: &[(f64, Vector2<f64>)], noise: f64) -> Option<bool> {
    let farthest = path.iter().map(|(_, shift)| shift.norm());
    let farthest = farthest.max_by(f64::total_cmp)?;
    if path.len() < FEWEST {
        return Some(farthest > MOVED * noise);
    }
    let curve = smooth_curve(path, noise)?;
    let at = |turn: f64| curve * Vector2::new(turn, turn * turn);
    let length = path.iter().map(|(turn, _)| at(*turn).norm());
    let length = length.max_by(f64::total_cmp)?;
    if length <= MOVED * noise {
        return Some(false);
    }
    let mut misses: Vec<f64> = path
        .iter()
        .map(|(t, shift)| (at(*t) - shift).norm())
        .collect();
    misses.sort_by(f64::total_cmp);
    (misses[misses.len() / 2] < LOOSE * length).then_some(true)
}

/// Shift for each unit of turn and of squared turn, with little say for far-off points.
fn smooth_curve(path: &[(f64, Vector2<f64>)], noise: f64) -> Option<Matrix2<f64>> {
    let mut weights = vec![1.0; path.len()];
    let mut curve = Matrix2::zeros();
    for _ in 0..10 {
        let (mut square, mut pull) = (Matrix2::zeros(), Matrix2::zeros());
        for ((turn, shift), weight) in path.iter().zip(&weights) {
            let powers = Vector2::new(*turn, turn * turn);
            square += powers * powers.transpose() * *weight;
            pull += shift * powers.transpose() * *weight;
        }
        curve = pull * square.try_inverse()?;
        for ((turn, shift), weight) in path.iter().zip(&mut weights) {
            let miss = (curve * Vector2::new(*turn, turn * turn) - shift).norm();
            *weight = (2.0 * noise / miss).min(1.0);
        }
    }
    Some(curve)
}

#[cfg(test)]
mod tests {
    use super::*;

    const TURNS: [f64; 8] = [0.1, 0.2, 0.3, 0.4, -0.1, -0.2, -0.3, -0.4];

    fn judge(place: impl Fn(f64) -> f64) -> Option<bool> {
        let path = TURNS.map(|turn| (turn, Vector2::new(place(turn), 0.0)));
        moves_along(&path, 0.4)
    }

    #[test]
    fn a_point_that_follows_the_turn_moves() {
        assert_eq!(judge(|turn| 100.0 * turn), Some(true));
        assert_eq!(judge(|turn| 100.0 * turn * turn), Some(true));
        assert_eq!(
            judge(|turn| if turn == 0.3 { 90.0 } else { 100.0 * turn }),
            Some(true)
        );
    }

    #[test]
    fn one_wrong_picture_does_not_move_a_point() {
        assert_eq!(
            judge(|turn| if turn == 0.3 { 50.0 } else { 0.0 }),
            Some(false)
        );
    }

    #[test]
    fn a_point_that_jumps_about_is_not_clear() {
        assert_eq!(judge(|turn| 20.0 * (40.0 * turn).sin()), None);
    }
}
