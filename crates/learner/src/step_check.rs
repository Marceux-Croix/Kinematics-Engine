//! Tells from the followed points whether a motor that counts its steps still stands where it
//! says.
//!
//! What goes in: the places of the points at the reference pose, their places now that every
//! count is back at the reference pose, and how each motor moves them. What comes out: how far
//! each motor stands from the reference pose, and how far off that number can be. No model of the
//! machine is needed, so the check also works before anything is learned.

use nalgebra::{DMatrix, DVector};
use serde::{Deserialize, Serialize};

/// The place of each point of all cameras, with its blur. `None` where a point is not seen.
pub(crate) type Places = Vec<Option<([f64; 2], f64)>>;

/// The usual error of a followed point, in pixels. The errors of neighbors are alike, so this is
/// more than the noise of one point.
const NOISE: f64 = 0.6;
/// Nothing turns farther than this (radians) without a sign. It keeps the numbers of a motor that
/// moves no point finite.
const FARTHEST: f64 = 1.0;
/// Rounds of the calculation. Each one gives the points that do not fit less weight.
const ROUNDS: usize = 40;
/// A motor that is nearer to its place than this (radians) counts as there. One cycle of 4 full
/// steps is more, even behind a gearbox of 10 to 1.
const SAME: f64 = 0.01;
/// So many usual errors are the most that chance explains.
const SURE: f64 = 4.0;
/// When the error of a motor is this many times larger than with all points, too few of its points
/// are found again.
const TOO_FEW: f64 = 2.5;

/// A point must go this many times its usual error between two looks to count as moved. The others
/// would only add their errors, and a motor that moves nothing would seem to move many points.
const MOVED: f64 = 3.0;
/// The place at the reference pose lies in the middle of the two looks beside it, up to this share of
/// the way between them. A point that jumped once is off by half of the way: it does not show the
/// motor.
const UNEVEN: f64 = 0.25;

/// This share of the moved points goes no farther than a point can that is far from the axis. In
/// surveys of simulated arms, at most one point of ten was followed wrongly.
const USUAL: f64 = 0.8;
/// A point that goes this many times farther than those was followed wrongly. The points of one
/// part at the end of an arm all go about equally far.
const FARTHER: f64 = 2.0;

/// How each motor moves the points near the reference pose.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub(crate) struct Response {
    /// For each motor, the pixels that each point moves for one radian. `None` where it was not
    /// seen. A motor that is not checked has none.
    by_motor: Vec<Option<Vec<Option<[f64; 2]>>>>,
    /// The usual error of these numbers for each motor, in pixels for one radian.
    errors: Vec<f64>,
}

/// Where the motors stand, seen from the reference pose.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Stand {
    /// How far each motor is from its place in the reference pose, in radians. Zero for a motor
    /// that is not checked.
    pub off: Vec<f64>,
    /// The usual error of each of these numbers.
    pub error: Vec<f64>,
}

/// Leaves out points that went much farther than the others: they were followed wrongly. Without
/// this, two or three of them decide about a motor that moves its part only a little.
fn without_slipped(effects: Vec<Option<[f64; 2]>>) -> Vec<Option<[f64; 2]>> {
    let size = |effect: &[f64; 2]| effect[0].hypot(effect[1]);
    let sizes = effects.iter().flatten().map(size);
    let mut sizes: Vec<f64> = sizes.filter(|size| *size > 0.0).collect();
    sizes.sort_by(f64::total_cmp);
    let Some(usual) = sizes.get((USUAL * sizes.len() as f64) as usize) else {
        return effects;
    };
    let most = FARTHER * usual;
    let effects = effects.into_iter();
    effects
        .map(|effect| effect.filter(|effect| size(effect) <= most))
        .collect()
}

impl Response {
    /// For so many motors, none of them known yet.
    pub fn new(motors: usize) -> Self {
        Self {
            by_motor: vec![None; motors],
            errors: vec![0.0; motors],
        }
    }

    /// Keeps how a motor moves the points, from a look at the reference pose and two looks with the
    /// motor turned by `step` below it and above it.
    pub fn learn(&mut self, motor: usize, at: &Places, sides: [&Places; 2], step: f64) {
        // Both looks have an error.
        let error = NOISE * 2.0_f64.sqrt();
        let turn = 2.0 * step;
        let [below, above] = sides;
        let of_point = |((at, below), above): ((&Option<_>, &Option<_>), &Option<_>)| {
            type Seen = ([f64; 2], f64);
            let ((from, _), (to, _)): (Seen, Seen) = ((*below)?, (*above)?);
            let way = [0, 1].map(|axis| to[axis] - from[axis]);
            let size = way[0].hypot(way[1]);
            if size <= MOVED * error {
                return Some([0.0; 2]);
            }
            let (at, _): Seen = (*at)?;
            let middle = [0, 1].map(|axis| (from[axis] + to[axis]) / 2.0 - at[axis]);
            let is_even = middle[0].hypot(middle[1]) <= UNEVEN * size;
            is_even.then(|| way.map(|way| way / turn))
        };
        self.errors[motor] = error / turn;
        let points = at.iter().zip(below).zip(above);
        let effects = points.map(of_point).collect();
        self.by_motor[motor] = Some(without_slipped(effects));
    }

    /// The same with only one of the motors.
    pub fn only(&self, motor: usize) -> Self {
        let mut only = Self::new(self.by_motor.len());
        only.by_motor[motor].clone_from(&self.by_motor[motor]);
        only.errors[motor] = self.errors[motor];
        only
    }

    /// Finds how far each motor stands from the reference pose. It makes the sum of the distances
    /// between the expected and the seen places small, and not the sum of their squares. So points
    /// that slipped do not decide, and the few points of the last part still show its motor.
    pub fn stand(&self, reference: &Places, now: &Places) -> Stand {
        let checked: Vec<usize> = (0..self.by_motor.len())
            .filter(|&motor| self.by_motor[motor].is_some())
            .collect();
        let columns: Vec<&Vec<_>> = self.by_motor.iter().flatten().collect();
        let mut effects = vec![];
        let mut shifts = vec![];
        for (point, (from, to)) in reference.iter().zip(now).enumerate() {
            let (Some((from, _)), Some((to, blur))) = (from, to) else {
                continue;
            };
            let own: Option<Vec<[f64; 2]>> = columns.iter().map(|column| column[point]).collect();
            let Some(own) = own else { continue };
            for axis in [0, 1] {
                effects.extend(own.iter().map(|effect| effect[axis] / blur));
                shifts.push((to[axis] - from[axis]) / blur);
            }
        }
        let effects = DMatrix::from_row_iterator(shifts.len(), checked.len(), effects);
        let shifts = DVector::from_vec(shifts);
        let hold = DMatrix::identity(checked.len(), checked.len()) * (NOISE / FARTHEST).powi(2);
        let mut off = DVector::zeros(checked.len());
        let mut missed = shifts.clone();
        for _ in 0..ROUNDS {
            let mut weighed = effects.clone();
            for row in (0..missed.len()).step_by(2) {
                let miss = missed[row].hypot(missed[row + 1]);
                weighed.rows_mut(row, 2).scale_mut(NOISE / miss.max(NOISE));
            }
            let pull = weighed.transpose() * &shifts;
            let system = weighed.transpose() * &effects + &hold;
            let Some(solved) = system.cholesky() else {
                break;
            };
            off = solved.solve(&pull);
            missed = &shifts - &effects * &off;
        }
        let mut sizes: Vec<f64> = missed.iter().map(|miss| miss.abs()).collect();
        sizes.sort_by(f64::total_cmp);
        // The middle size of a random error is 0.67 of its standard deviation.
        let noise = sizes.get(sizes.len() / 2).map_or(NOISE, |m| m / 0.67);
        let spread = (effects.transpose() * &effects + &hold).try_inverse();
        let mut stand = Stand {
            off: vec![0.0; self.by_motor.len()],
            error: vec![0.0; self.by_motor.len()],
        };
        for (index, &motor) in checked.iter().enumerate() {
            stand.off[motor] = off[index];
            let own = spread
                .as_ref()
                .map_or(FARTHEST, |s| s[(index, index)].sqrt());
            // The errors of the response make a motor look clearer than it is.
            let column = effects.column(index);
            let moved = column.iter().filter(|effect| **effect != 0.0).count() as f64;
            let whole = column.norm_squared();
            let sure = whole - moved * self.errors[motor].powi(2);
            let blown_up = if sure > 0.0 {
                whole / sure
            } else {
                f64::INFINITY
            };
            stand.error[motor] = (own * noise.max(NOISE) * blown_up).min(FARTHEST);
        }
        stand
    }
}

impl Stand {
    /// The motors that stand elsewhere, more surely than chance explains.
    pub fn away(&self) -> Vec<usize> {
        let is_away = |&motor: &usize| self.off[motor].abs() > self.least(motor);
        (0..self.off.len()).filter(is_away).collect()
    }

    /// The smallest distance from the reference pose that this look would show, in radians.
    pub fn least(&self, motor: usize) -> f64 {
        SAME.max(SURE * self.error[motor])
    }

    /// How many usual errors a motor stands off.
    pub fn clearness(&self, motor: usize) -> f64 {
        self.off[motor].abs() / self.error[motor].max(f64::MIN_POSITIVE)
    }

    /// Whether the place of a motor is known better than it has to be.
    pub fn shows_well(&self, motor: usize) -> bool {
        self.error[motor] < SAME
    }

    /// Whether this look shows each motor about as well as `best` does. Otherwise so many points
    /// are lost that it tells nothing.
    pub fn is_as_clear_as(&self, best: &Self) -> bool {
        let mut motors = 0..self.off.len();
        motors.all(|motor| self.is_as_clear_for(motor, best))
    }

    /// The same for one motor.
    pub fn is_as_clear_for(&self, motor: usize, best: &Self) -> bool {
        self.least(motor) <= TOO_FEW * best.least(motor)
    }

    /// The angle by which the count of each motor is corrected after this look, or `None`.
    ///
    /// A motor that is far off makes the others look a little off too, and most of all those that
    /// the pictures show poorly. So of these only the clearest is corrected at a time, and the
    /// others wait for the next look.
    pub fn corrections(&self) -> Vec<Option<f64>> {
        let away = self.away().into_iter();
        let clearest = away.max_by(|&a, &b| self.clearness(a).total_cmp(&self.clearness(b)));
        let is_due = |motor: &usize| clearest == Some(*motor) || self.shows_well(*motor);
        (0..self.off.len())
            .map(|motor| Some(motor).filter(is_due).map(|motor| self.off[motor]))
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Points on two parts. The first motor moves all of them, and the second one only the last
    /// ten, sideways to the first.
    const POINTS: usize = 60;

    fn places(turns: [f64; 2]) -> Places {
        let place = |point: usize| {
            let along = 100.0 + 10.0 * point as f64;
            let own = if point >= POINTS - 10 { turns[1] } else { 0.0 };
            // A little error that is not alike for any two points.
            let error = 0.3 * (point as f64 * 2.4 + 50.0 * turns[0]).sin();
            Some((
                [
                    200.0 + 150.0 * own + error,
                    along + 300.0 * turns[0] - error,
                ],
                1.0,
            ))
        };
        (0..POINTS).map(place).collect()
    }

    fn response() -> Response {
        let mut response = Response::new(3);
        // The motor in the middle measures its position, so nothing checks it.
        let at = places([0.0, 0.0]);
        let sides = |turn: [f64; 2]| [places(turn.map(|by| -by)), places(turn)];
        let ([a, b], [c, d]) = (sides([0.05, 0.0]), sides([0.0, 0.05]));
        response.learn(0, &at, [&a, &b], 0.05);
        response.learn(2, &at, [&c, &d], 0.05);
        response
    }

    #[test]
    fn a_machine_in_its_place_is_not_away() {
        let stand = response().stand(&places([0.0, 0.0]), &places([0.001, -0.001]));
        assert!(stand.away().is_empty(), "{stand:?}");
    }

    #[test]
    fn it_finds_how_far_each_motor_is_away() {
        let stand = response().stand(&places([0.0, 0.0]), &places([-0.05, 0.126]));
        assert_eq!(stand.away(), [0, 2]);
        assert!((stand.off[0] + 0.05).abs() < 0.003, "{stand:?}");
        assert!((stand.off[2] - 0.126).abs() < 0.005, "{stand:?}");
        assert_eq!((stand.off[1], stand.error[1]), (0.0, 0.0));
    }

    #[test]
    fn points_that_slipped_do_not_look_like_lost_steps() {
        let mut now = places([0.0, 0.0]);
        for (index, place) in now.iter_mut().flatten().step_by(5).enumerate() {
            place.0[index % 2] += 30.0 + 9.0 * index as f64;
        }
        let stand = response().stand(&places([0.0, 0.0]), &now);
        assert!(stand.away().is_empty(), "{stand:?}");
    }

    /// The last motor moves its points by a few pixels only, and two points were followed wrongly,
    /// evenly to both sides.
    #[test]
    fn points_that_went_too_far_do_not_decide_about_a_motor_that_moves_little() {
        let (at, mut sides) = (
            places([0.0, 0.0]),
            [places([0.0, -0.05]), places([0.0, 0.05])],
        );
        for (side, way) in sides.iter_mut().zip([-60.0, 60.0]) {
            side[3].as_mut().unwrap().0[1] += way;
            side[POINTS - 1].as_mut().unwrap().0[0] -= way;
        }
        let mut response = response();
        response.learn(2, &at, [&sides[0], &sides[1]], 0.05);
        let stand = response.stand(&at, &places([0.0, 0.126]));
        assert_eq!(stand.away(), [2]);
        assert!((stand.off[2] - 0.126).abs() < 0.01, "{stand:?}");
    }

    #[test]
    fn points_that_jumped_once_do_not_show_a_motor() {
        let at = places([0.0, 0.0]);
        let mut jumped = at.clone();
        for place in jumped[POINTS - 10..].iter_mut().flatten() {
            place.0[0] += 5.0;
        }
        let mut response = response();
        response.learn(2, &at, [&at, &jumped], 0.05);
        assert!(response.stand(&at, &at).least(2) > 1.0);
    }

    #[test]
    fn a_motor_that_moves_nothing_shows_nothing() {
        let mut response = response();
        let still = places([0.0, 0.0]);
        response.learn(2, &still, [&still, &still], 0.05);
        let stand = response.stand(&places([0.0, 0.0]), &places([0.0, 0.126]));
        assert!(!stand.away().contains(&2));
        assert!(stand.least(2) > 1.0, "{stand:?}");
    }

    #[test]
    fn of_the_motors_that_show_poorly_only_the_clearest_is_corrected() {
        let stand = Stand {
            off: vec![0.002, 0.2, 0.3, 0.0],
            error: vec![0.001, 0.02, 0.05, 0.05],
        };
        assert_eq!(stand.away(), [1, 2]);
        assert_eq!(stand.corrections(), [Some(0.002), Some(0.2), None, None]);
    }

    #[test]
    fn a_look_that_lost_the_points_of_a_motor_is_not_clear() {
        let reference = places([0.0, 0.0]);
        let best = response().stand(&reference, &reference);
        let mut now = reference.clone();
        now[POINTS - 10..].fill(None);
        let stand = response().stand(&reference, &now);
        assert!(!stand.is_as_clear_as(&best));
        assert!(best.is_as_clear_as(&best));
    }
}
