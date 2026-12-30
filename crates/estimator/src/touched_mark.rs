//! Calculates how far the touches of one mark miss each other.
//!
//! The same spot of a link touched one fixed place in several poses. The joints of a right
//! machine bring the spot to the same place each time. Neither the spot nor the place is known.
//! For given joints, both follow from linear least squares, so they are no unknowns of the
//! solver.

use nalgebra::{Isometry3, Matrix3, Point3, Vector3};

/// Returns how many independent numbers `count` touches of a mark say about the joints: three for
/// each touch, less three for the place and three for the spot.
pub(crate) fn equations(count: usize) -> usize {
    (3 * count).saturating_sub(6).max(1)
}

/// Returns the shift of the spot from the place at each touch, in units of the fit. `links` holds
/// the motion of the link to each touch.
///
/// Touches in which the link hardly turned do not show where the spot is. The spot is then taken
/// near `usual`, a place on the link. `looseness` is the touch error as a share of the size of
/// the machine: with it, this pull is as weak as the knowledge that the spot is somewhere on the
/// machine.
pub(crate) fn mark_misses(
    links: &[Isometry3<f64>],
    usual: Point3<f64>,
    looseness: f64,
) -> Vec<Vector3<f64>> {
    let count = links.len() as f64;
    let turns: Vec<Matrix3<f64>> = links
        .iter()
        .map(|link| *link.rotation.to_rotation_matrix().matrix())
        .collect();
    let places: Vec<Vector3<f64>> = links.iter().map(|link| (link * usual).coords).collect();
    // The best place of the mark is the mean of the touches, so only differences from the mean
    // count.
    let mean_turn = turns.iter().sum::<Matrix3<f64>>() / count;
    let mean_place = places.iter().sum::<Vector3<f64>>() / count;
    let mut square = Matrix3::identity() * looseness * looseness;
    let mut pull = Vector3::zeros();
    for (turn, place) in turns.iter().zip(&places) {
        let turn = turn - mean_turn;
        square += turn.transpose() * turn;
        pull -= turn.transpose() * (place - mean_place);
    }
    let from_usual = square
        .cholesky()
        .map_or(Vector3::zeros(), |square| square.solve(&pull));
    let miss = |(turn, place): (&Matrix3<f64>, &Vector3<f64>)| {
        place - mean_place + (turn - mean_turn) * from_usual
    };
    turns.iter().zip(&places).map(miss).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        Fit,
        test_arm::{JOINTS, arm, on_mark},
        touches::Touches,
    };

    fn largest(fit: &Fit, touches: &Touches) -> f64 {
        // Another place on the link than the spot.
        let usual = Point3::new(0.0, -0.3, 1.0);
        let misses = mark_misses(&touches.links(fit), usual, 1e-4);
        misses.iter().map(|miss| miss.norm()).fold(0.0, f64::max)
    }

    #[test]
    fn only_the_right_machine_brings_the_spot_back_to_the_mark() {
        let fit = arm();
        let touches = Touches::new(&fit, 4, &[0.0; JOINTS], &on_mark(&fit, 5));
        assert!(largest(&fit, &touches) < 1e-5);
        let mut wrong = fit.clone();
        wrong.screws[4] = wrong.screws[4].adjusted([0.05, 0.0, 0.0, 0.0]);
        assert!(largest(&wrong, &touches) > 1e-4);
        assert_eq!(equations(touches.count()), 9);
    }

    #[test]
    fn touches_in_one_pose_never_miss() {
        let same = Touches::new(&arm(), 4, &[0.0; JOINTS], &vec![vec![0.3; JOINTS]; 2]);
        assert!(largest(&arm(), &same) < 1e-12);
    }
}
