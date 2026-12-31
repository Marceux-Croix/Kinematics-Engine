//! Notices when a camera has moved, from the things behind the arm.

use crate::{
    Drift, Gray,
    corners::find_clear_corners,
    flow::{Patch, follow},
    near::near_moving,
};
use device::times_usual_width;

mod stored;

/// The view of one camera at a time when its place was known.
#[derive(Clone)]
pub struct Steady {
    first: Vec<Gray>,
    /// Marks that look still while the arm makes small moves. Some are on the arm.
    still: Vec<[f32; 2]>,
    /// Marks well away from the arm.
    background: Vec<[f32; 2]>,
}

/// Picture sizes that are used, each half the size of the one before.
const LEVELS: usize = 5;
/// Most marks of each kind.
const POINTS: usize = 80;
/// Least distance between two marks, in pixels.
const SPACING: f32 = 25.0;
/// With fewer points than this in the background, nothing can be said.
const FEWEST: usize = 12;
/// When fewer of them than this are found again, the camera looks elsewhere.
const FEWEST_AGAIN: usize = 5;
/// On a plain wall, the best corners are noise, and noise is never found again. The
/// corners of a mark that differs from the wall by about 15 of 255 steps pass.
const CLEAR: f32 = 2000.0;
/// Points keep this share of the picture width away from everything that moves. The
/// middle of a dark arm often looks still, because dark moves in front of dark.
const AWAY: f32 = 1.0 / 20.0;
/// A mark counts as found when following it back misses its start by less than this. This limit
/// and the next one are in pixels of a picture of the usual width.
const ROUND_TRIP: f64 = 0.7;
/// Least likeness of a found mark, up to 1.
const ALIKE: f32 = 0.8;
/// A mark that shifted less than this stands where it stood.
const IN_PLACE: f64 = 1.0;
/// When this share of the marks stands where it stood, the camera did not move: that would
/// shift them all. The other marks are on things that move by themselves, as a curtain does.
const ENOUGH_IN_PLACE: f64 = 0.25;
/// A bumped camera shifts the marks once, and once more when somebody puts it back. A mark that
/// shifts more often from one look to the next is on a thing that moves by itself.
const MOST_BUMPS: usize = 2;
/// Widest shift that is searched, in pixels of the smallest picture.
const WIDEST: i32 = 12;

impl Steady {
    /// `moves` tells whether the arm has been seen at a pixel.
    pub fn new(first: Gray, moves: impl Fn(usize, usize) -> bool) -> Self {
        let away = (AWAY * first.width as f32) as usize;
        let near = near_moving([first.width, first.height], &moves, away);
        let is_away = |x: usize, y: usize| !near[y * first.width + x];
        let still = find_clear_corners(&first, |x, y| !moves(x, y), POINTS, SPACING, CLEAR);
        let background = find_clear_corners(&first, is_away, POINTS, SPACING, CLEAR);
        Self {
            first: first.pyramid(LEVELS),
            still,
            background,
        }
    }

    /// Leaves out the marks that keep moving in these pictures, which show the arm at its first
    /// pose, one after the other.
    pub fn without_restless<'a>(mut self, rests: impl Iterator<Item = &'a Gray> + Clone) -> Self {
        self.still = self.calm(&self.still, rests.clone());
        self.background = self.calm(&self.background, rests);
        self
    }

    /// The first picture itself.
    pub fn first(&self) -> &Gray {
        &self.first[0]
    }

    /// Usual shift of the still marks since then, in pixels of a picture of the usual width. In a
    /// larger picture, the same change of focus shifts the marks by more pixels. The arm must be
    /// back at its first pose. The shift is infinite when the marks cannot be found again, and
    /// `None` when there never were enough.
    pub fn shift(&self, now: &Gray) -> Option<f64> {
        if self.still.len() < FEWEST {
            return None;
        }
        let shifts = self.shifts_of(&self.still, now);
        if let Some(shift) = shift_in_place(&shifts, self.still.len()) {
            return Some(shift);
        }
        if shifts.len() < FEWEST_AGAIN.max(self.still.len() / 4) {
            return Some(f64::INFINITY);
        }
        Some(shifts[shifts.len() / 2])
    }

    /// The same shift of the marks behind the arm, which may stand anywhere now. It can
    /// cover many of them, so lost marks say nothing. `None` when few are found again.
    pub fn shift_behind(&self, now: &Gray) -> Option<f64> {
        let shifts = self.shifts_of(&self.background, now);
        if let Some(shift) = shift_in_place(&shifts, shifts.len()) {
            return Some(shift);
        }
        (shifts.len() >= FEWEST_AGAIN).then(|| shifts[shifts.len() / 2])
    }

    /// The marks that shifted at most `MOST_BUMPS` times over these pictures.
    fn calm<'a>(&self, marks: &[[f32; 2]], rests: impl Iterator<Item = &'a Gray>) -> Vec<[f32; 2]> {
        let mut last: Vec<[f64; 2]> = marks.iter().map(|spot| outer(*spot)).collect();
        let places = last.clone();
        let mut moves = vec![0; marks.len()];
        for rest in rests {
            let found = self.find(rest, &places);
            for ((last, moves), now) in last.iter_mut().zip(&mut moves).zip(found) {
                let Some(now) = now else { continue };
                if self.apart(*last, now) > IN_PLACE {
                    *moves += 1;
                }
                *last = now;
            }
        }
        let calm = marks.iter().zip(moves);
        calm.filter(|(_, moves)| *moves <= MOST_BUMPS)
            .map(|(mark, _)| *mark)
            .collect()
    }

    /// The distance between two places, in pixels of a picture of the usual width.
    fn apart(&self, a: [f64; 2], b: [f64; 2]) -> f64 {
        (a[0] - b[0]).hypot(a[1] - b[1]) / times_usual_width(self.first().width)
    }

    /// How far each mark that is found again has shifted, smallest first.
    fn shifts_of(&self, marks: &[[f32; 2]], now: &Gray) -> Vec<f64> {
        let places: Vec<[f64; 2]> = marks.iter().map(|spot| outer(*spot)).collect();
        let found = self.find(now, &places).into_iter().zip(&places);
        let mut shifts: Vec<f64> = found
            .filter_map(|(now, then)| Some(self.apart(*then, now?)))
            .collect();
        shifts.sort_by(f64::total_cmp);
        shifts
    }

    /// How the whole picture has changed since then, for example by autofocus.
    /// Without a background to compare, nothing is known and nothing is changed.
    pub fn drift(&self, now: &Gray) -> Drift {
        let places: Vec<[f64; 2]> = self.background.iter().map(|spot| outer(*spot)).collect();
        let found = self.find(now, &places).into_iter();
        let pairs: Vec<_> = places
            .iter()
            .zip(found)
            .filter_map(|(then, now)| Some((*then, now?)))
            .collect();
        Drift::between(&pairs).unwrap_or(Drift::NONE)
    }

    /// Finds places of the first picture again, also after a wide shift.
    pub fn find(&self, now: &Gray, places: &[[f64; 2]]) -> Vec<Option<[f64; 2]>> {
        let now = now.clone().pyramid(LEVELS);
        let shift = rough_shift(&self.first[LEVELS - 1], &now[LEVELS - 1]);
        let shifted = self.find_near(&now, places, shift);
        if shift == [0, 0] {
            return shifted;
        }
        // A large arm in front of a plain wall can look like a shift of the whole
        // picture. The camera stands still when more is found without the shift.
        let still = self.find_near(&now, places, [0, 0]);
        let count = |found: &[Option<[f64; 2]>]| found.iter().flatten().count();
        if count(&still) >= count(&shifted) {
            still
        } else {
            shifted
        }
    }

    /// `shift` is in pixels of the smallest picture.
    fn find_near(
        &self,
        now: &[Gray],
        places: &[[f64; 2]],
        shift: [i32; 2],
    ) -> Vec<Option<[f64; 2]>> {
        let shift = shift.map(|cells| (cells << (LEVELS - 1)) as f32);
        let find = |place: &[f64; 2]| {
            let start = place.map(|value| (value - 0.5) as f32);
            let guess = Patch::at([start[0] + shift[0], start[1] + shift[1]]);
            let (found, alike) = follow(&self.first, now, start, guess)?;
            let (back, _) = follow(now, &self.first, found.place, Patch::at(start))?;
            let miss = self.apart(outer(back.place), *place);
            (alike > ALIKE && miss < ROUND_TRIP).then(|| outer(found.place))
        };
        places.iter().map(find).collect()
    }
}

/// Usual shift of the marks that stand where they stood, when these are enough of `all` marks.
/// The shifts are sorted.
fn shift_in_place(shifts: &[f64], all: usize) -> Option<f64> {
    let standing = shifts.partition_point(|shift| *shift < IN_PLACE);
    let is_enough = standing >= FEWEST_AGAIN && standing as f64 >= ENOUGH_IN_PLACE * all as f64;
    is_enough.then(|| shifts[standing / 2])
}

/// Pixel centers lie half a pixel in from the corner of the picture.
fn outer(place: [f32; 2]) -> [f64; 2] {
    place.map(|value| f64::from(value) + 0.5)
}

/// The whole-pixel shift at which two small pictures are most alike.
fn rough_shift(old: &Gray, new: &Gray) -> [i32; 2] {
    let shifts = (-WIDEST..=WIDEST).flat_map(|y| (-WIDEST..=WIDEST).map(move |x| [x, y]));
    let unlike = |[dx, dy]: [i32; 2]| -> f32 {
        let pairs = || {
            let rows =
                (0..old.height as i32).filter(|y| (0..new.height as i32).contains(&(y + dy)));
            rows.flat_map(|y| {
                let columns =
                    (0..old.width as i32).filter(|x| (0..new.width as i32).contains(&(x + dx)));
                columns.map(move |x| (x, y))
            })
            .map(|(x, y)| {
                let was = old.at(x as usize, y as usize);
                (was, new.at((x + dx) as usize, (y + dy) as usize))
            })
        };
        let count = pairs().count() as f32;
        // A change of the exposure is not a shift.
        let brighter = pairs().map(|(was, is)| is - was).sum::<f32>() / count;
        pairs()
            .map(|(was, is)| (is - was - brighter).abs())
            .sum::<f32>()
            / count
    };
    shifts
        .map(|shift| (unlike(shift), shift))
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map_or([0, 0], |(_, shift)| shift)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A wall with small marks, with a dark bar in front of it.
    fn wall_behind_bar(bar: usize, wide: usize) -> Gray {
        let (width, height) = (640, 480);
        let mark = |x: usize, y: usize| {
            let (column, row) = (x / 40, y / 40);
            let corner = (
                12 + (column * 7 + row * 3) % 9,
                10 + (column * 5 + row * 11) % 13,
            );
            (corner.0..corner.0 + 7).contains(&(x % 40))
                && (corner.1..corner.1 + 7).contains(&(y % 40))
        };
        let values = (0..width * height)
            .map(|index| (index % width, index / width))
            .map(|(x, y)| match (bar..bar + wide).contains(&x) {
                true => 20.0,
                false if mark(x, y) => 165.0,
                false => 180.0,
            })
            .collect();
        Gray {
            width,
            height,
            values,
        }
    }

    #[test]
    fn a_large_arm_that_moves_is_not_a_shift() {
        let steady = Steady::new(wall_behind_bar(160, 200), |x, _| (150..500).contains(&x));
        let shift = steady.shift(&wall_behind_bar(290, 200)).unwrap();
        assert!(shift < 0.5, "{shift}");
    }

    #[test]
    fn marks_that_the_arm_covers_later_are_not_a_shift() {
        let steady = Steady::new(wall_behind_bar(0, 100), |x, _| x < 130);
        let far = wall_behind_bar(130, 430);
        assert_eq!(steady.shift(&far), Some(f64::INFINITY));
        assert!(steady.shift_behind(&far).is_none_or(|shift| shift < 0.5));
    }

    /// A wall with a few marks, of which the first ones are hidden.
    fn wall_with_marks(count: usize, hidden: usize) -> Gray {
        let mut wall = Gray {
            width: 640,
            height: 480,
            values: vec![180.0; 640 * 480],
        };
        for index in hidden * 81..count * 81 {
            let (mark, spot) = (index / 81, index % 81);
            let (x, y) = (
                60 + 130 * (mark % 5) + spot % 9,
                60 + 120 * (mark / 5) + spot / 9,
            );
            wall.values[y * 640 + x] = 90.0;
        }
        wall
    }

    #[test]
    fn a_few_lost_marks_are_not_a_shift() {
        let steady = Steady::new(wall_with_marks(13, 0), |_, _| false);
        let marks = steady.still.len();
        assert!(marks >= FEWEST);
        let shift = steady.shift(&wall_with_marks(13, 6)).unwrap();
        assert!(shift < 0.5, "{shift} with {marks} marks");
        let elsewhere = steady.shift(&wall_with_marks(13, 13)).unwrap();
        assert!(elsewhere > 100.0);
    }

    /// The wall with everything left of `edge` moved to the right, as a curtain before it.
    fn wall_with_curtain(edge: usize, moved: usize) -> Gray {
        let wall = wall_behind_bar(0, 0);
        let from = |x: usize| if x < edge { x.saturating_sub(moved) } else { x };
        let places = 0..wall.values.len();
        let values = places.map(|index| wall.at(from(index % wall.width), index / wall.width));
        Gray {
            values: values.collect(),
            ..wall
        }
    }

    /// A change of focus makes a picture a little larger. In a picture with more pixels, the
    /// same change covers more of them.
    #[test]
    fn a_change_of_focus_is_the_same_shift_in_a_large_picture() {
        let shift = |width: usize| {
            let wall = |larger: f64| {
                let (cell, height) = (width as f64 / 32.0, width * 9 / 16);
                let from =
                    |at: usize, middle: usize| middle as f64 + (at as f64 - middle as f64) / larger;
                let value = |index: usize| {
                    let x = from(index % width, width / 2) / cell;
                    let y = from(index / width, height / 2) / cell;
                    let wave = (4.1 * x + 1.3 * (y * 0.7).sin()).sin() * (3.7 * y + x).cos();
                    (120.0 + 90.0 * (12.0 * wave).tanh()) as f32
                };
                Gray {
                    width,
                    height,
                    values: (0..width * height).map(value).collect(),
                }
            };
            let steady = Steady::new(wall(1.0), |_, _| false);
            steady.shift(&wall(1.006)).unwrap()
        };
        let [usual, large] = [1280, 1920].map(shift);
        assert!(usual > 1.0, "{usual}");
        assert!((usual - large).abs() < 0.2 * usual, "{usual} {large}");
    }

    #[test]
    fn a_curtain_that_sways_is_not_a_moved_camera() {
        let steady = Steady::new(wall_with_curtain(400, 0), |_, _| false);
        let swayed = steady.shift(&wall_with_curtain(400, 6)).unwrap();
        assert!(swayed < 0.5, "{swayed}");
        // A moved camera shifts all marks.
        let bumped = steady.shift(&wall_with_curtain(640, 6)).unwrap();
        assert!((bumped - 6.0).abs() < 0.5, "{bumped}");
    }

    #[test]
    fn marks_that_move_again_and_again_are_left_out_but_not_those_of_a_bumped_camera() {
        let new = || Steady::new(wall_with_curtain(640, 0), |_, _| false);
        let left = |shifts: [usize; 5]| {
            let looks = shifts.map(|shift| wall_with_curtain(640, shift));
            new().without_restless(looks.iter()).still.len()
        };
        let all = new().still.len();
        assert!(left([4, 1, 5, 2, 6]) < FEWEST.min(all / 4));
        // Bumped once: the marks still tell it.
        assert_eq!(left([0, 0, 6, 6, 6]), all);
    }

    /// Only the edges of a dark arm change visibly when it moves a little.
    #[test]
    fn marks_on_a_dark_arm_are_not_background() {
        let mut first = wall_behind_bar(160, 60);
        for index in 0..12 * 49 {
            let (mark, spot) = (index / 49, index % 49);
            let (x, y) = (187 + spot % 7, 30 + 35 * mark + spot / 7);
            first.values[y * 640 + x] = 90.0;
        }
        let edges = |x: usize, _| (155..165).contains(&x) || (215..225).contains(&x);
        let steady = Steady::new(first, edges);
        let on_arm = |spot: &&[f32; 2]| (160.0..220.0).contains(&spot[0]);
        assert_eq!(steady.background.iter().filter(on_arm).count(), 0);
        assert!(steady.background.len() >= FEWEST);
    }
}
