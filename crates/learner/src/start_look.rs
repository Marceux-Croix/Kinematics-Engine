//! What a machine whose motors only count their steps looks like at the start position of its
//! learning run.
//!
//! What goes in: one new picture of each camera, taken while the machine rests. What comes out: how
//! far each counting motor stands from the start position, or why the pictures do not tell. It
//! can be stored beside the model, so it also works after the counts were lost with the power.

use crate::{
    look_again::is_bumped,
    step_check::{Places, Response, Stand},
    watcher::BUMPED,
};
use serde::{Deserialize, Serialize};
use vision::{ClassicTracker, Gray, Steady, Tracker};

/// A motor is shown when the pictures would tell that it stands this far away (radians), which
/// is 3 degrees. Parts of the learning data may disagree about an axis by as much.
const SHOWN: f64 = 0.052;

/// The pictures of the start position, the points on the machine, and how each motor moves them.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct StartLook {
    /// The motors, in the order of the numbers in `Found`.
    motors: Vec<String>,
    /// One for each camera.
    views: Vec<View>,
    response: Response,
}

/// What one camera saw.
#[derive(Clone, Serialize, Deserialize)]
struct View {
    steady: Steady,
    /// Where the points of the machine are in the picture of `steady`.
    places: Vec<[f64; 2]>,
    /// The camera was moved since then, so its picture tells nothing any more.
    #[serde(default)]
    is_old: bool,
}

impl std::fmt::Debug for View {
    fn fmt(&self, formatter: &mut std::fmt::Formatter) -> std::fmt::Result {
        write!(formatter, "a view with {} points", self.places.len())
    }
}

/// What new pictures tell.
#[derive(Clone, Debug, PartialEq)]
pub enum Finding {
    /// Where the motors stand.
    Found(Found),
    /// No camera stands where it stood.
    CamerasMoved,
    /// Too few points of the machine are where they can be found.
    Unseen,
}

/// How far the motors stand from the start position. All angles are in radians.
#[derive(Clone, Debug, PartialEq)]
pub struct Found {
    /// One for each motor. Zero for a motor that measures its position, and for a hidden one.
    pub off: Vec<f64>,
    /// The motors that stand elsewhere, more surely than chance explains.
    pub away: Vec<usize>,
    /// The motors that the pictures show too poorly to tell.
    pub hidden: Vec<usize>,
    stand: Stand,
}

impl Found {
    /// The smallest distance from the start position that this look would show, in radians.
    pub fn least(&self, motor: usize) -> f64 {
        self.stand.least(motor)
    }

    /// The motors that are farther away than `play` and the error of the look.
    pub fn away_by(&self, play: f64) -> Vec<usize> {
        let is_away = |&motor: &usize| self.off[motor].abs() > self.stand.least(motor) + play;
        self.away.iter().copied().filter(is_away).collect()
    }

    /// The correction of each count that this look is good enough for. The others need a new look
    /// after these motors have turned.
    pub fn corrections(&self) -> Vec<Option<f64>> {
        let corrections = self.stand.corrections().into_iter().enumerate();
        let is_shown = |motor: &usize| !self.hidden.contains(motor);
        corrections
            .map(|(motor, by)| by.filter(|_| is_shown(&motor)))
            .collect()
    }

    /// How far each motor stands off, where this is clearly more than the error of the look, and
    /// zero elsewhere.
    pub fn clear_off(&self) -> Vec<f64> {
        const CLEAR: f64 = 2.0;
        let motors = 0..self.off.len();
        let is_clear = |motor: usize| self.stand.clearness(motor) > CLEAR;
        motors
            .map(|motor| {
                if is_clear(motor) {
                    self.off[motor]
                } else {
                    0.0
                }
            })
            .collect()
    }
}

impl StartLook {
    /// `views` has the first picture of each camera with the places of its points there, and
    /// `response` how the motors move the points of all cameras.
    pub(crate) fn new(
        motors: Vec<String>,
        views: impl Iterator<Item = (Steady, Vec<[f64; 2]>)>,
        response: Response,
    ) -> Self {
        let views = views.map(|(steady, places)| View {
            steady,
            places,
            is_old: false,
        });
        Self {
            motors,
            views: views.collect(),
            response,
        }
    }

    /// Learns the same from pictures that were taken near the start position. `swings` has, for
    /// each motor that counts, its number, its turn to each side in radians, and the pictures of all
    /// cameras after the turn below and after the one above. For tests and other programs that did
    /// not run the learning.
    pub fn from_swings(
        motors: Vec<String>,
        views: Vec<(Steady, Vec<[f64; 2]>)>,
        swings: &[(usize, f64, [Vec<Gray>; 2])],
    ) -> Self {
        let response = Response::new(motors.len());
        let mut look = Self::new(motors, views.into_iter(), response);
        let views = look.views.iter();
        let at = views.flat_map(|view| view.places.iter().map(|place| Some((*place, 1.0))));
        let at: Places = at.collect();
        for (motor, turn, pictures) in swings {
            let [below, above] = pictures.each_ref().map(|pictures| {
                let pictures: Vec<_> = pictures.iter().map(Some).collect();
                look.places_in(&pictures)
            });
            look.response.learn(*motor, &at, [&below, &above], *turn);
        }
        look
    }

    /// The names of the motors.
    pub fn motors(&self) -> &[String] {
        &self.motors
    }

    /// The first picture of each camera. `None` when one of them has a new place since then.
    pub fn first_pictures(&self) -> Option<Vec<Steady>> {
        let views = self.views.iter();
        views
            .map(|view| (!view.is_old).then(|| view.steady.clone()))
            .collect()
    }

    /// Whether a camera is left that can tell something.
    pub fn is_useful(&self) -> bool {
        self.views.iter().any(|view| !view.is_old)
    }

    /// Leaves out a camera that has a new place now.
    pub fn forget_camera(&mut self, camera: usize) {
        if let Some(view) = self.views.get_mut(camera) {
            view.is_old = true;
        }
    }

    /// Tells where the counting motors stand. `now` has one picture for each camera, or `None`.
    /// The motors that measure must be at the start position.
    pub fn judge(&self, now: &[Option<Gray>]) -> Finding {
        if now.len() != self.views.len() {
            return Finding::CamerasMoved;
        }
        let views = self.views.iter().zip(now);
        let usable: Vec<Option<&Gray>> = views
            .map(|(view, now)| now.as_ref().filter(|now| view.can_use(now)))
            .collect();
        if usable.iter().all(Option::is_none) {
            return Finding::CamerasMoved;
        }
        let reference = self.reference(&usable);
        let stand = self.response.stand(&reference, &self.places_in(&usable));
        // What the same cameras would show if they found all points again.
        let best = self.response.stand(&reference, &reference);
        let shown = |&motor: &usize| best.least(motor) <= SHOWN;
        let (shown, hidden): (Vec<_>, Vec<_>) = (0..self.motors.len()).partition(shown);
        // A motor that is always shown poorly says nothing about this look.
        if !shown
            .iter()
            .all(|&motor| stand.is_as_clear_for(motor, &best))
        {
            return Finding::Unseen;
        }
        // What the pictures say about a hidden motor is chance.
        let is_shown = |motor: &usize| shown.contains(motor);
        let off = stand.off.iter().enumerate();
        Finding::Found(Found {
            off: off
                .map(|(motor, off)| if is_shown(&motor) { *off } else { 0.0 })
                .collect(),
            away: stand.away().into_iter().filter(is_shown).collect(),
            hidden,
            stand,
        })
    }

    /// The places of the points at the start position, for the cameras that have a picture.
    fn reference(&self, usable: &[Option<&Gray>]) -> Places {
        let views = self.views.iter().zip(usable);
        let places = views.flat_map(|(view, now)| {
            let places = view.places.iter();
            places.map(move |place| now.map(|_| (*place, 1.0)))
        });
        places.collect()
    }

    /// Finds the points in one picture of each camera.
    fn places_in(&self, now: &[Option<&Gray>]) -> Places {
        let views = self.views.iter().zip(now);
        let places = views.flat_map(|(view, now)| match now {
            Some(now) => view.find(now),
            None => vec![None; view.places.len()],
        });
        places.collect()
    }
}

impl View {
    /// Whether the camera still stands where it stood. The things behind the machine tell it
    /// best, because the machine may stand elsewhere. A camera that shows nothing to compare
    /// cannot be used: a moved one would not be noticed.
    fn can_use(&self, now: &Gray) -> bool {
        let first = self.steady.first();
        if self.is_old || [first.width, first.height] != [now.width, now.height] {
            return false;
        }
        match self.steady.shift_behind(now) {
            Some(shift) => shift <= BUMPED,
            None => self.steady.shift(now).is_some() && !is_bumped(&self.steady, now),
        }
    }

    /// The places of the points in a new picture, without a change of the focus.
    fn find(&self, now: &Gray) -> Places {
        let drift = self.steady.drift(now);
        // It needs no network files and no picture before this one.
        let first = self.steady.first().clone();
        let mut tracker = ClassicTracker::with_points(first, &self.places);
        let found = tracker.next(now.clone()).into_iter();
        found
            .map(|seen| seen.map(|seen| (drift.undo(seen.place), seen.blur)))
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SIZE: [usize; 2] = [640, 480];
    /// Pixels that a point moves for one radian.
    const ALONG: f64 = 150.0;

    /// Uneven marks on a wall, and two parts of a machine in front of it. Both motors move the
    /// marks of the second part, and the first motor also those of the first part.
    fn picture(turns: [f64; 2], bump: f64) -> Gray {
        let mut values = vec![200.0_f32; SIZE[0] * SIZE[1]];
        let mut mark = |x: f64, y: f64, dark: f32, size: f64| {
            for (index, value) in values.iter_mut().enumerate() {
                let at = [index % SIZE[0], index / SIZE[0]].map(|v| v as f64 + 0.5);
                let far = (at[0] - x).powi(2) + (at[1] - y).powi(2);
                *value -= dark * (-far / size).exp() as f32;
            }
        };
        for n in 0..40 {
            let n = f64::from(n);
            let x = 20.0 + (n * 73.0) % 600.0;
            mark(x + bump, 20.0 + (n * 31.0) % 110.0, 110.0, 9.0 + n % 7.0);
        }
        for ([x, y], n) in points().into_iter().zip(0..) {
            let second = if n >= 20 { turns[1] } else { 0.0 };
            let [x, y] = [x + ALONG * turns[0] + bump, y + ALONG * second];
            mark(
                x,
                y,
                60.0 + f64::from(n * 7 % 50) as f32,
                8.0 + f64::from(n % 5),
            );
        }
        Gray {
            width: SIZE[0],
            height: SIZE[1],
            values,
        }
    }

    fn points() -> Vec<[f64; 2]> {
        (0..40)
            .map(|n| {
                let (row, column) = (n / 10, n % 10);
                let uneven = f64::from((n * 17) % 9);
                [
                    120.0 + 40.0 * f64::from(column) + uneven,
                    230.0 + 50.0 * f64::from(row) - uneven,
                ]
            })
            .collect()
    }

    fn look() -> StartLook {
        let steady = Steady::new(picture([0.0; 2], 0.0), |_, y| y > 180);
        let turn = 0.09;
        let swing = |motor: usize| {
            let pictures = [-turn, turn].map(|turn| {
                let mut turns = [0.0; 2];
                turns[motor] = turn;
                vec![picture(turns, 0.0)]
            });
            (motor, turn, pictures)
        };
        let names = vec!["1".into(), "2".into()];
        StartLook::from_swings(names, vec![(steady, points())], &[swing(0), swing(1)])
    }

    fn judged(look: &StartLook, turns: [f64; 2], bump: f64) -> Finding {
        look.judge(&[Some(picture(turns, bump))])
    }

    #[test]
    fn a_stored_look_knows_the_start_position_and_how_far_a_motor_is_away() {
        let text = serde_json::to_string(&look()).unwrap();
        let look: StartLook = serde_json::from_str(&text).unwrap();
        let Finding::Found(there) = judged(&look, [0.0; 2], 0.0) else {
            panic!("the points are there");
        };
        assert!(
            there.away.is_empty() && there.hidden.is_empty(),
            "{there:?}"
        );
        let Finding::Found(away) = judged(&look, [0.0, 0.06], 0.0) else {
            panic!("the points are near");
        };
        assert_eq!(away.away, [1], "{away:?}");
        assert!((away.off[1] - 0.06).abs() < 0.005, "{away:?}");
        assert!(away.away_by(0.07).is_empty());
        assert!(away.clear_off()[1] > 0.05);
    }

    #[test]
    fn a_moved_camera_tells_nothing() {
        let mut look = look();
        assert_eq!(judged(&look, [0.0; 2], 9.0), Finding::CamerasMoved);
        // The machine stands off by just as much as the camera hides.
        let hidden = [-9.0 / ALONG, 0.0];
        assert_eq!(judged(&look, hidden, 9.0), Finding::CamerasMoved);
        assert_eq!(look.judge(&[None]), Finding::CamerasMoved);
        assert_eq!(look.judge(&[]), Finding::CamerasMoved);
        look.forget_camera(0);
        assert!(!look.is_useful());
        assert_eq!(judged(&look, [0.0; 2], 0.0), Finding::CamerasMoved);
    }

    #[test]
    fn a_machine_that_is_far_away_is_never_taken_for_there() {
        for turns in [[0.4, 0.0], [0.0, -0.5], [1.2, 0.7]] {
            match judged(&look(), turns, 0.0) {
                Finding::Found(found) => assert!(!found.away.is_empty(), "{turns:?}"),
                other => assert_eq!(other, Finding::Unseen, "{turns:?}"),
            }
        }
    }

    #[test]
    fn a_motor_that_moves_nothing_in_the_pictures_is_hidden() {
        let steady = Steady::new(picture([0.0; 2], 0.0), |_, y| y > 180);
        let still = || vec![picture([0.0; 2], 0.0)];
        let moved = |turn| vec![picture([turn, 0.0], 0.0)];
        let swings = [
            (0, 0.09, [moved(-0.09), moved(0.09)]),
            (1, 0.09, [still(), still()]),
        ];
        let names = vec!["1".into(), "2".into()];
        let look = StartLook::from_swings(names, vec![(steady, points())], &swings);
        let Finding::Found(found) = judged(&look, [0.0; 2], 0.0) else {
            panic!("the points are there");
        };
        assert_eq!(found.hidden, [1]);
    }
}
