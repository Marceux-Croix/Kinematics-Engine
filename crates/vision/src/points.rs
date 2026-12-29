//! Picks the points to follow in the first picture.

use crate::{Gray, corners::find_corners, on_machine::on_machine, tracker::VISIBLE_CHANGE};

const POINTS: usize = 260;
const SPACING: f32 = 7.0;

/// Places with clear detail on the machine. `moving` holds two pictures for each motor,
/// turned one way and then the other.
pub fn pick_points(first: &Gray, moving: &[Gray]) -> Vec<[f32; 2]> {
    let on = on_machine(first, moving, VISIBLE_CHANGE);
    let near_machine = |x: usize, y: usize| {
        let around = [(0, 0), (3, 0), (0, 3), (6, 3), (3, 6)];
        around
            .iter()
            .any(|(dx, dy)| on[(y + dy - 3) * first.width + x + dx - 3])
    };
    find_corners(first, near_machine, POINTS, SPACING)
}
