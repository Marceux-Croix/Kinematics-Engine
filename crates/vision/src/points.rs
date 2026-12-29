//! Picks the points to follow in the first picture.

use crate::{Gray, corners::find_corners, on_machine::on_machine, tracker::VISIBLE_CHANGE};

const POINTS: usize = 260;
const SPACING: f32 = 7.0;
/// Between the clear details, places are taken this far apart, in pixels.
const FILL: usize = 11;
const MOST_PLAIN: usize = 140;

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

/// More places where the machine shows no clear detail near the `clear` ones. Small and plain
/// parts get enough points only this way. A tracker must know places by what is around them
/// to follow these.
pub fn pick_plain_points(first: &Gray, moving: &[Gray], clear: &[[f32; 2]]) -> Vec<[f32; 2]> {
    let on = on_machine(first, moving, VISIBLE_CHANGE);
    let mut points: Vec<[f32; 2]> = vec![];
    for y in (FILL..first.height - FILL).step_by(FILL / 2) {
        for x in (FILL..first.width - FILL).step_by(FILL / 2) {
            let near = |[a, b]: &[f32; 2]| (a - x as f32).hypot(b - y as f32) < FILL as f32;
            let inside = [(0, 0), (3, 0), (0, 3)].iter().all(|(dx, dy)| {
                on[(y + dy) * first.width + x + dx] && on[(y - dy) * first.width + x - dx]
            });
            if inside && !clear.iter().chain(&points).any(near) {
                points.push([x as f32, y as f32]);
            }
        }
    }
    // Too many for the time that it takes: every part keeps its share.
    let every = points.len().div_ceil(MOST_PLAIN).max(1);
    points.into_iter().step_by(every).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A bright bar, 60 pixels wide, that gets darker to one side and has no clear detail in
    /// the middle.
    fn bar(shift: usize) -> Gray {
        let (width, height) = (200, 120);
        let value = |x: usize, y: usize| {
            let on = (60 + shift..120 + shift).contains(&x) && y > 30 && y < 90;
            if on {
                80.0 + 2.0 * (x - shift - 60) as f32
            } else {
                40.0
            }
        };
        let places = (0..height).flat_map(|y| (0..width).map(move |x| (x, y)));
        Gray {
            width,
            height,
            values: places.map(|(x, y)| value(x, y)).collect(),
        }
    }

    #[test]
    fn plain_points_lie_on_the_machine_and_apart_from_the_others() {
        let (first, moving) = (bar(20), [bar(0), bar(40)]);
        let clear = pick_points(&first, &moving);
        let plain = pick_plain_points(&first, &moving, &clear);
        assert!(!plain.is_empty() && plain.len() <= MOST_PLAIN);
        for (index, [x, y]) in plain.iter().enumerate() {
            assert!(
                (78.0..=142.0).contains(x) && (28.0..=92.0).contains(y),
                "{x} {y}"
            );
            let others = clear.iter().chain(&plain[..index]);
            assert!(
                others
                    .into_iter()
                    .all(|[a, b]| (a - x).hypot(b - y) >= FILL as f32)
            );
        }
    }
}
