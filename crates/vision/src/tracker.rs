//! The tracker interface and the classical tracker behind it.

use crate::{
    Gray,
    corners::find_corners,
    flow::{Patch, follow},
};

/// Follows a fixed set of points. Every tracker, classical or neural, gives the
/// same answer: one pixel per point, or `None` where a point is not seen.
pub trait Tracker {
    /// Picks points in the first picture. `moving` holds pictures in which the
    /// arm has moved, which show where the arm is.
    fn start(&mut self, first: Gray, moving: &[Gray]) -> Vec<[f64; 2]>;

    fn next(&mut self, picture: Gray) -> Vec<Option<[f64; 2]>>;

    /// Goes back to the first picture, because the arm is there again.
    fn restart(&mut self);
}

const LEVELS: usize = 4;
const POINTS: usize = 260;
const SPACING: f32 = 7.0;
/// Brightness change, in steps of 255, that counts as movement.
pub const VISIBLE_CHANGE: f32 = 14.0;
/// A point is lost when following it back misses its start by this many pixels.
const ROUND_TRIP: f32 = 0.5;
const ALIKE: f32 = 0.85;

#[derive(Default)]
pub struct ClassicTracker {
    first: Vec<Gray>,
    last: Vec<Gray>,
    points: Vec<Point>,
}

struct Point {
    start: [f32; 2],
    /// The patch of the first picture, as it lies in the last picture.
    now: Option<Patch>,
}

impl Tracker for ClassicTracker {
    fn start(&mut self, first: Gray, moving: &[Gray]) -> Vec<[f64; 2]> {
        let changed: Vec<bool> = (0..first.values.len())
            .map(|index| {
                let differs = |other: &Gray| (other.values[index] - first.values[index]).abs();
                moving.iter().any(|other| differs(other) > VISIBLE_CHANGE)
            })
            .collect();
        let near_change = |x: usize, y: usize| {
            let around = [(0, 0), (3, 0), (0, 3), (6, 3), (3, 6)];
            around
                .iter()
                .any(|(dx, dy)| changed[(y + dy - 3) * first.width + x + dx - 3])
        };
        let corners = find_corners(&first, near_change, POINTS, SPACING);
        self.points = corners
            .into_iter()
            .map(|start| Point {
                start,
                now: Some(Patch::at(start)),
            })
            .collect();
        self.first = first.pyramid(LEVELS);
        self.last.clone_from(&self.first);
        self.points
            .iter()
            .map(|point| center(point.start))
            .collect()
    }

    fn next(&mut self, picture: Gray) -> Vec<Option<[f64; 2]>> {
        let new = picture.pyramid(LEVELS);
        for point in &mut self.points {
            point.now = point
                .now
                .and_then(|before| step(&self.first, &self.last, &new, point.start, before));
        }
        self.last = new;
        let places = self.points.iter();
        places.map(|point| Some(center(point.now?.place))).collect()
    }

    fn restart(&mut self) {
        self.last.clone_from(&self.first);
        for point in &mut self.points {
            point.now = Some(Patch::at(point.start));
        }
    }
}

/// Follows a point from the last picture, checks it by going back, then matches
/// it with the first picture so that small errors do not add up.
fn step(
    first: &[Gray],
    last: &[Gray],
    new: &[Gray],
    start: [f32; 2],
    before: Patch,
) -> Option<Patch> {
    let (moved, _) = follow(last, new, before.place, Patch::at(before.place))?;
    let (back, _) = follow(new, last, moved.place, Patch::at(moved.place))?;
    let miss = (back.place[0] - before.place[0]).hypot(back.place[1] - before.place[1]);
    if miss > ROUND_TRIP {
        return None;
    }
    let guess = Patch {
        place: moved.place,
        shape: multiply(moved.shape, before.shape),
    };
    let (patch, alike) = follow(&first[..1], &new[..1], start, guess)?;
    let drift = (patch.place[0] - moved.place[0]).hypot(patch.place[1] - moved.place[1]);
    (alike > ALIKE && drift < 3.0).then_some(patch)
}

fn multiply(a: [f32; 4], b: [f32; 4]) -> [f32; 4] {
    [
        a[0] * b[0] + a[1] * b[2],
        a[0] * b[1] + a[1] * b[3],
        a[2] * b[0] + a[3] * b[2],
        a[2] * b[1] + a[3] * b[3],
    ]
}

/// Pixel centers lie half a pixel in from the corner of the picture.
fn center(place: [f32; 2]) -> [f64; 2] {
    place.map(|value| f64::from(value) + 0.5)
}
