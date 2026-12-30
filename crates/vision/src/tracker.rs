//! The tracker interface and the classical tracker behind it.

use crate::{
    Gray,
    flow::{Patch, follow},
    neighbors::{guess, supported},
    points::pick_points,
    search::shift,
    workers::{step_back, workers},
};
use std::thread;

/// Where a point is seen in one picture.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Seen {
    /// In pixels, from the top left corner of the picture.
    pub place: [f64; 2],
    /// How many times less exact than a sharp place it is.
    pub blur: f64,
    /// The turn and stretch of the picture around it as `[a, b, c, d]`, where the tracker
    /// measured them: the offset `(x, y)` from the place goes to `(a x + b y, c x + d y)`.
    pub shape: Option<[f64; 4]>,
}

impl Seen {
    /// A place that is as exact as a sharp one.
    pub fn sharp(place: [f64; 2]) -> Self {
        Self {
            place,
            blur: 1.0,
            shape: None,
        }
    }
}

/// Follows a fixed set of points. Every tracker, classical or neural, gives the
/// same answer: one place per point, or `None` where a point is not seen.
pub trait Tracker {
    /// Picks points in the first picture. `moving` shows where the machine is: two
    /// pictures for each motor, turned one way and then the other.
    fn start(&mut self, first: Gray, moving: &[Gray]) -> Vec<[f64; 2]>;

    /// Follows the points into the next picture, and gives their places in the order of
    /// `start`.
    fn next(&mut self, picture: Gray) -> Vec<Option<Seen>>;

    /// Goes back to the first picture, because the arm is there again.
    fn restart(&mut self);

    /// Follows the points through a whole move, which begins at the first picture. A
    /// tracker that looks at several pictures at once does better here than in `next`.
    fn follow(&mut self, pictures: Vec<Gray>) -> Vec<Vec<Option<Seen>>> {
        self.restart();
        pictures.into_iter().map(|now| self.next(now)).collect()
    }
}

/// Picture sizes that are used, each half the size of the one before.
const LEVELS: usize = 4;
/// Brightness change, in steps of 255, that counts as movement.
pub const VISIBLE_CHANGE: f32 = 14.0;
/// A point is lost when following it back misses its start by this many pixels.
const ROUND_TRIP: f32 = 0.7;
/// Least likeness to the first picture, up to 1.
const ALIKE: f32 = 0.80;
/// A point that comes back without the help of neighbors must match this well.
const CLEARLY_ALIKE: f32 = 0.93;

/// Follows points by matching small patches from picture to picture. It needs no neural
/// network.
#[derive(Default)]
pub struct ClassicTracker {
    first: Vec<Gray>,
    last: Vec<Gray>,
    points: Vec<Point>,
}

/// One point that `ClassicTracker` follows. Places have pixel centers at whole numbers.
struct Point {
    /// Its place in the first picture.
    start: [f32; 2],
    /// The patch of the first picture, as it lies in the last picture.
    now: Option<Patch>,
    /// Where it was last seen.
    seen: Patch,
    /// How far it moved between the last two pictures.
    speed: [f32; 2],
}

impl Tracker for ClassicTracker {
    fn start(&mut self, first: Gray, moving: &[Gray]) -> Vec<[f64; 2]> {
        self.points = pick_points(&first, moving)
            .into_iter()
            .map(|start| Point {
                start,
                now: Some(Patch::at(start)),
                seen: Patch::at(start),
                speed: [0.0, 0.0],
            })
            .collect();
        self.first = first.pyramid(LEVELS);
        self.last.clone_from(&self.first);
        self.points
            .iter()
            .map(|point| center(point.start))
            .collect()
    }

    fn next(&mut self, picture: Gray) -> Vec<Option<Seen>> {
        let new = picture.pyramid(LEVELS);
        let (first, last) = (&self.first, &self.last);
        let advance = |point: &mut Point| {
            let Some(before) = point.now else { return };
            let follow = |speed: [f32; 2], levels: usize| {
                let pictures = [&first[..], &last[..levels], &new[..levels]];
                step(pictures, point.start, before, speed)
            };
            // The arm often goes on as it did. Otherwise the point may have jumped.
            point.now = follow(point.speed, LEVELS)
                .or_else(|| follow([0.0, 0.0], LEVELS))
                .or_else(|| follow(shift(last, &new, before.place)?, 2));
            if let Some(now) = point.now {
                point.speed = [0, 1].map(|axis| now.place[axis] - before.place[axis]);
            }
        };
        // No point needs another one here, so each processor takes some.
        let share = self.points.len().div_ceil(workers()).max(1);
        thread::scope(|scope| {
            for part in self.points.chunks_mut(share) {
                let advance = &advance;
                scope.spawn(move || {
                    step_back();
                    part.iter_mut().for_each(advance);
                });
            }
        });
        self.drop_slipped();
        self.find_lost(&new);
        self.drop_slipped();
        for point in &mut self.points {
            point.seen = point.now.unwrap_or(point.seen);
        }
        self.last = new;
        let places = self.points.iter();
        places
            .map(|point| Some(Seen::sharp(center(point.now?.place))))
            .collect()
    }

    fn restart(&mut self) {
        self.last.clone_from(&self.first);
        for point in &mut self.points {
            point.now = Some(Patch::at(point.start));
            point.seen = Patch::at(point.start);
            point.speed = [0.0, 0.0];
        }
    }
}

impl ClassicTracker {
    /// Lets go of points that no longer move with the points around them.
    fn drop_slipped(&mut self) {
        let followed = |point: &Point| Some((point.start, point.now?.place));
        let pairs: Vec<_> = self.points.iter().filter_map(followed).collect();
        let kept = supported(&pairs);
        let points = self.points.iter_mut().filter(|point| point.now.is_some());
        for (point, _) in points.zip(kept).filter(|(_, kept)| !kept) {
            point.now = None;
        }
    }

    /// Looks for lost points where their neighbors say that they are, or else where they
    /// were last. Points that are found this way help to find the next ones.
    fn find_lost(&mut self, new: &[Gray]) {
        const ROUNDS: usize = 3;
        for _ in 0..ROUNDS {
            let followed: Vec<_> = self
                .points
                .iter()
                .filter_map(|point| Some((point.start, point.now?.place)))
                .collect();
            let mut found = 0;
            for point in self.points.iter_mut().filter(|point| point.now.is_none()) {
                let (near, alike) = match guess(point.start, &followed) {
                    Some(near) => (near, ALIKE),
                    None => (point.seen, CLEARLY_ALIKE),
                };
                point.now = match_first(&self.first, new, point.start, near, alike);
                found += usize::from(point.now.is_some());
                point.speed = [0.0, 0.0];
            }
            if found == 0 {
                return;
            }
        }
    }
}

/// Matches a point with the first picture, near a guess, when it is at least so much alike.
fn match_first(
    first: &[Gray],
    new: &[Gray],
    start: [f32; 2],
    guess: Patch,
    least: f32,
) -> Option<Patch> {
    let (patch, alike) = follow(&first[..1], &new[..1], start, guess)?;
    let drift = (patch.place[0] - guess.place[0]).hypot(patch.place[1] - guess.place[1]);
    (alike > least && drift < 3.0).then_some(patch)
}

/// Follows a point from the last picture, checks it by going back, then matches
/// it with the first picture so that small errors do not add up.
fn step(
    [first, last, new]: [&[Gray]; 3],
    start: [f32; 2],
    before: Patch,
    speed: [f32; 2],
) -> Option<Patch> {
    let ahead = [0, 1].map(|axis| before.place[axis] + speed[axis]);
    let (moved, _) = follow(last, new, before.place, Patch::at(ahead))?;
    let (back, _) = follow(new, last, moved.place, Patch::at(before.place))?;
    let miss = (back.place[0] - before.place[0]).hypot(back.place[1] - before.place[1]);
    if miss > ROUND_TRIP {
        return None;
    }
    let guess = Patch {
        place: moved.place,
        shape: multiply(moved.shape, before.shape),
    };
    match_first(first, new, start, guess, ALIKE)
}

/// Returns the product of two 2 by 2 patch shapes, `a` times `b`.
fn multiply(a: [f32; 4], b: [f32; 4]) -> [f32; 4] {
    [
        a[0] * b[0] + a[1] * b[2],
        a[0] * b[1] + a[1] * b[3],
        a[2] * b[0] + a[3] * b[2],
        a[2] * b[1] + a[3] * b[3],
    ]
}

/// Pixel centers lie half a pixel in from the corner of the picture.
pub fn center(place: [f32; 2]) -> [f64; 2] {
    place.map(|value| f64::from(value) + 0.5)
}
