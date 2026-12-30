//! Finds places where two parts are pinned together, from how each of them moves.
//!
//! What goes in: the turn and shift of two parts in each pose. What comes out: the place of the
//! pin, the size of the second part compared with the first, and how well the two stay together
//! there. A pin is a place that both parts carry the same way in every pose. This is a linear
//! equation, also when the size of one part is not known yet. One camera does not show that
//! size, so the pin has to give it.

use nalgebra::{DMatrix, DVector, Matrix2, Point2, Rotation2, Vector2};

/// Motion in one plane: a turn about the origin, then a shift, pose by pose.
#[derive(Clone)]
pub(crate) struct PlaneMotion {
    /// The turn in each pose, in radians.
    pub turns: Vec<f64>,
    /// The shift in each pose.
    pub shifts: Vec<Vector2<f64>>,
}

/// A place that two parts share at the reference pose.
#[derive(Clone, Copy, Debug)]
pub(crate) struct SharedPlace {
    /// The place in the plane, in the size of the first part.
    pub place: Point2<f64>,
    /// The factor that brings the second part to the size of the first.
    pub size: f64,
    /// Usual distance between the two parts at this place over all poses.
    pub apart: f64,
}

impl PlaneMotion {
    /// Returns the motion of a part that turns about a fixed place.
    pub fn about(center: &Point2<f64>, turns: Vec<f64>) -> Self {
        let shift = |turn: &f64| center.coords - Rotation2::new(*turn) * center.coords;
        Self {
            shifts: turns.iter().map(shift).collect(),
            turns,
        }
    }

    /// Returns the turn of a pose as a matrix.
    fn matrix(&self, pose: usize) -> Matrix2<f64> {
        Rotation2::new(self.turns[pose]).into_inner()
    }

    /// Returns the same motion for a part that is `size` times as large.
    pub fn resized(mut self, size: f64) -> Self {
        self.shifts.iter_mut().for_each(|shift| *shift *= size);
        self
    }

    /// Returns the place about which the part turns, if there is one. It always gives the best
    /// place: only when `apart` is small does the place really stand still.
    pub fn fixed_place(&self) -> Option<SharedPlace> {
        let (effect, target) = self.rows(2, |pose, row, effect| {
            let still = Matrix2::identity() - self.matrix(pose);
            effect.fixed_view_mut::<2, 2>(row, 0).copy_from(&still);
            self.shifts[pose]
        });
        let answer = solve(&effect, &target)?;
        Some(SharedPlace {
            place: Point2::new(answer[0], answer[1]),
            size: 1.0,
            apart: usual(&(effect * answer - target)),
        })
    }

    /// Returns the place where this part, whose size is known, is pinned to another one. Also
    /// here, the pin is real only when `apart` is small. `None` when the size of the other part
    /// would not be positive.
    ///
    /// A part that hardly turns hides its size: a small part on a short crank then moves as a
    /// large one on a long crank does. Such a part keeps the size in which it was found.
    pub fn pinned_to(&self, other: &Self) -> Option<SharedPlace> {
        let (effect, target) = self.rows(3, |pose, row, effect| {
            let apart = self.matrix(pose) - other.matrix(pose);
            effect.fixed_view_mut::<2, 2>(row, 0).copy_from(&apart);
            effect
                .fixed_view_mut::<2, 1>(row, 2)
                .copy_from(&-other.shifts[pose]);
            -self.shifts[pose]
        });
        let answer = if hides_size(&effect) {
            let sized = &target - effect.column(2);
            let place = solve(&effect.columns(0, 2).into_owned(), &sized)?;
            DVector::from_vec(vec![place[0], place[1], 1.0])
        } else {
            solve(&effect, &target)?
        };
        (answer[2] > 0.0).then(|| SharedPlace {
            place: Point2::new(answer[0], answer[1]),
            size: answer[2],
            apart: usual(&(effect * &answer - target)),
        })
    }

    /// Builds a linear system with two equations for each pose. `fill` writes the factors of
    /// the unknowns from the given row on, and returns the right side.
    fn rows(
        &self,
        unknowns: usize,
        fill: impl Fn(usize, usize, &mut DMatrix<f64>) -> Vector2<f64>,
    ) -> (DMatrix<f64>, DVector<f64>) {
        let poses = self.turns.len();
        let mut effect = DMatrix::zeros(2 * poses, unknowns);
        let mut target = DVector::zeros(2 * poses);
        for pose in 0..poses {
            let value = fill(pose, 2 * pose, &mut effect);
            target.fixed_rows_mut::<2>(2 * pose).copy_from(&value);
        }
        (effect, target)
    }
}

/// Returns whether nearly the same motion comes from another size at another place, so that the
/// system does not show the size.
fn hides_size(effect: &DMatrix<f64>) -> bool {
    /// Smallest singular value, as a share of the largest one, that still shows the size.
    const HARDLY: f64 = 0.05;
    let mut even = effect.clone();
    for mut column in even.column_iter_mut() {
        let length = column.norm().max(1e-12);
        column /= length;
    }
    let sizes = even.singular_values();
    sizes.min() < HARDLY * sizes.max()
}

/// Solves a linear system by least squares.
fn solve(effect: &DMatrix<f64>, target: &DVector<f64>) -> Option<DVector<f64>> {
    effect.clone().svd(true, true).solve(target, 1e-9).ok()
}

/// Returns the middle length of the errors, which come in pairs (x, y).
fn usual(errors: &DVector<f64>) -> f64 {
    let mut apart: Vec<f64> = (0..errors.len() / 2)
        .map(|pose| errors[2 * pose].hypot(errors[2 * pose + 1]))
        .collect();
    apart.sort_by(f64::total_cmp);
    apart.get(apart.len() / 2).copied().unwrap_or(f64::INFINITY)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn turns() -> Vec<f64> {
        (-6..=6).map(|step| 0.1 * f64::from(step)).collect()
    }

    /// A bar on a crank, seen from far off its place, with the bar's own turn.
    fn on_crank(own: impl Fn(f64) -> f64) -> (PlaneMotion, PlaneMotion) {
        let crank = PlaneMotion::about(&Point2::new(1.0, 2.0), turns());
        let pin = Point2::new(1.3, 2.4);
        let bar_turns: Vec<f64> = turns().into_iter().map(own).collect();
        let shift = |(pose, turn): (usize, &f64)| {
            let there = crank.matrix(pose) * pin.coords + crank.shifts[pose];
            there - Rotation2::new(*turn) * pin.coords
        };
        let shifts = bar_turns.iter().enumerate().map(shift).collect();
        let bar = PlaneMotion {
            shifts,
            turns: bar_turns.clone(),
        };
        (crank, bar)
    }

    #[test]
    fn a_pin_and_the_size_of_the_part_are_found() {
        let (crank, bar) = on_crank(|turn| 0.4 * turn * turn - 0.3 * turn);
        let found = crank.pinned_to(&bar.resized(1.0 / 1.7)).unwrap();
        assert!((found.place - Point2::new(1.3, 2.4)).norm() < 1e-9);
        assert!((found.size - 1.7).abs() < 1e-9 && found.apart < 1e-9);
    }

    #[test]
    fn a_part_that_hardly_turns_keeps_the_size_that_it_shows() {
        let (crank, bar) = on_crank(|turn| 0.01 * turn);
        let found = crank.pinned_to(&bar).unwrap();
        assert!((found.place - Point2::new(1.3, 2.4)).norm() < 0.01);
        assert_eq!(found.size, 1.0);
    }

    #[test]
    fn a_part_without_a_fixed_place_has_none() {
        let (crank, bar) = on_crank(|turn| 0.4 * turn * turn - 0.3 * turn);
        assert!(bar.fixed_place().unwrap().apart > 0.01);
        let center = crank.fixed_place().unwrap();
        assert!((center.place - Point2::new(1.0, 2.0)).norm() < 1e-9 && center.apart < 1e-9);
    }
}
