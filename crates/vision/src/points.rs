//! Picks the points to follow in the first picture.

use crate::{Gray, corners::find_corners, on_machine::on_machine, tracker::VISIBLE_CHANGE};

const POINTS: usize = 260;
const SPACING: f32 = 7.0;
/// Between the clear details, places are taken this far apart, in pixels.
const FILL: usize = 11;
const MOST_FILLED: usize = 140;

/// Places with clear detail on the machine. `moving` holds two pictures for each motor,
/// turned one way and then the other.
pub fn pick_points(first: &Gray, moving: &[Gray]) -> Vec<[f32; 2]> {
    let on = on_machine(first, moving, VISIBLE_CHANGE);
    corners(first, &on)
}

/// The same places, and more in between where the machine shows no clear detail. Small and
/// plain parts get enough points only this way. A tracker must know places by what is
/// around them to follow these.
pub fn pick_more_points(first: &Gray, moving: &[Gray]) -> Vec<[f32; 2]> {
    let on = on_machine(first, moving, VISIBLE_CHANGE);
    let mut points = corners(first, &on);
    let clear = points.len();
    for y in (FILL..first.height - FILL).step_by(FILL / 2) {
        for x in (FILL..first.width - FILL).step_by(FILL / 2) {
            let near = |[a, b]: &[f32; 2]| (a - x as f32).hypot(b - y as f32) < FILL as f32;
            let inside = [(0, 0), (3, 0), (0, 3)].iter().all(|(dx, dy)| {
                on[(y + dy) * first.width + x + dx] && on[(y - dy) * first.width + x - dx]
            });
            if inside && !points.iter().any(near) {
                points.push([x as f32, y as f32]);
            }
        }
    }
    // Too many for the time that it takes: every part keeps its share.
    let filled = points.split_off(clear);
    let every = filled.len().div_ceil(MOST_FILLED).max(1);
    points.extend(filled.into_iter().step_by(every));
    points
}

fn corners(first: &Gray, on: &[bool]) -> Vec<[f32; 2]> {
    let near_machine = |x: usize, y: usize| {
        let around = [(0, 0), (3, 0), (0, 3), (6, 3), (3, 6)];
        around
            .iter()
            .any(|(dx, dy)| on[(y + dy - 3) * first.width + x + dx - 3])
    };
    find_corners(first, near_machine, POINTS, SPACING)
}
