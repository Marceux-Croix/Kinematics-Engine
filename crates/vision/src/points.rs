//! Picks the points to follow in the first picture.

use crate::{
    Gray, corners::find_own_corners, on_machine::on_machine, owners::owners, standing::Standing,
    tracker::VISIBLE_CHANGE,
};

/// Most points with clear detail.
const POINTS: usize = 260;
/// Least distance between them, in pixels.
const SPACING: f32 = 7.0;
/// Between the clear details, places are taken this far apart, in pixels.
const FILL: usize = 11;
/// Every moving part gets this many points, clear and plain together, if it has the room. It
/// gets no more plain ones than that: a place on a smooth surface follows the light and the
/// outline, so it slides on a part that turns, and all of them slide the same way. More of
/// them do not make the answer better, but pull it away from the clear points.
const FAIR: usize = 20;
/// All parts together get at most this many in that way.
const MOST_FAIR: usize = 320;
/// Where a small part has too few places, they are this far apart, in pixels.
const NARROW: usize = 6;

/// Pixels at the outline that belong to the machine although they did not seem to change.
const BORDER: usize = 1;
/// The spot and four places 3 pixels from it, each moved by 3 pixels to the right and down so
/// that no number is below zero.
const NEAR: [(usize, usize); 5] = [(3, 3), (3, 0), (0, 3), (6, 3), (3, 6)];

/// Places with clear detail on the machine. `moving` holds two pictures for each motor,
/// turned one way and then the other.
pub fn pick_points(first: &Gray, moving: &[Gray]) -> Vec<[f32; 2]> {
    let on = on_machine(first, moving, VISIBLE_CHANGE);
    let near_machine = |x: usize, y: usize| {
        NEAR.iter()
            .any(|(dx, dy)| on[(y + dy - 3) * first.width + x + dx - 3])
    };
    // Small shifts do not count as a change, so the machine seems smaller by that border.
    let is_own = |x: usize, y: usize| {
        let rows = y - BORDER..=y + BORDER;
        let mut near = rows.flat_map(|y| (x - BORDER..=x + BORDER).map(move |x| (x, y)));
        near.any(|(x, y)| on[y * first.width + x])
    };
    let mut points = find_own_corners(first, near_machine, is_own, 2 * POINTS, SPACING);
    let standing = Standing::new(first, moving);
    let (owner, _) = owners(first, moving, VISIBLE_CHANGE);
    points.retain(|&[x, y]| {
        let near = NEAR.iter().map(|(dx, dy)| {
            let (x, y) = (x as usize + dx - 3, y as usize + dy - 3);
            owner[y * first.width + x]
        });
        let motor = near.flatten().next();
        !motor.is_some_and(|motor| standing.stands(&[x, y], motor))
    });
    points.truncate(POINTS);
    points
}

/// More places where the machine shows no clear detail near the `clear` ones. Small and plain
/// parts get enough points only this way. A tracker must know places by what is around them
/// to follow these.
pub fn pick_plain_points(first: &Gray, moving: &[Gray], clear: &[[f32; 2]]) -> Vec<[f32; 2]> {
    let on = on_machine(first, moving, VISIBLE_CHANGE);
    let (owner, order) = owners(first, moving, VISIBLE_CHANGE);
    let owner_at = |[x, y]: [f32; 2]| owner[y as usize * first.width + x as usize];
    let inside = |x: usize, y: usize| {
        [(0, 0), (3, 0), (0, 3)].iter().all(|(dx, dy)| {
            on[(y + dy) * first.width + x + dx] && on[(y - dy) * first.width + x - dx]
        })
    };
    // Small parts come first, with as many places as they need, close together if they must.
    let fair = FAIR.min(MOST_FAIR / order.len().max(1));
    let mut points: Vec<[f32; 2]> = vec![];
    for &part in &order {
        for apart in [FILL, NARROW] {
            let taken: Vec<[f32; 2]> = clear.iter().chain(&points).copied().collect();
            let own = taken.iter().filter(|spot| owner_at(**spot) == Some(part));
            let missing = fair.saturating_sub(own.count());
            let is_own =
                |x: usize, y: usize| owner[y * first.width + x] == Some(part) && inside(x, y);
            points.extend(spread_out(places(first, apart, is_own, &taken), missing));
        }
    }
    points
}

/// Places that are wanted and at least `apart` pixels from each other and from those `taken`.
fn places(
    picture: &Gray,
    apart: usize,
    is_wanted: impl Fn(usize, usize) -> bool,
    taken: &[[f32; 2]],
) -> Vec<[f32; 2]> {
    let mut points: Vec<[f32; 2]> = vec![];
    for y in (FILL..picture.height - FILL).step_by(apart / 2) {
        for x in (FILL..picture.width - FILL).step_by(apart / 2) {
            let near = |[a, b]: &[f32; 2]| (a - x as f32).hypot(b - y as f32) < apart as f32;
            if is_wanted(x, y) && !taken.iter().chain(&points).any(near) {
                points.push([x as f32, y as f32]);
            }
        }
    }
    points
}

/// At most `most` of the points, evenly spread over them.
fn spread_out(points: Vec<[f32; 2]>, most: usize) -> Vec<[f32; 2]> {
    if most == 0 {
        return vec![];
    }
    let every = points.len().div_ceil(most).max(1);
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
        assert!(!plain.is_empty() && plain.len() <= FAIR);
        for (index, [x, y]) in plain.iter().enumerate() {
            assert!(
                (78.0..=142.0).contains(x) && (28.0..=92.0).contains(y),
                "{x} {y}"
            );
            let others = clear.iter().chain(&plain[..index]);
            assert!(
                others
                    .into_iter()
                    .all(|[a, b]| (a - x).hypot(b - y) >= NARROW as f32)
            );
        }
    }

    /// Points on a smooth surface slide, so more of them than needed make the answer worse.
    #[test]
    fn a_large_plain_part_gets_only_its_share() {
        let picture = |left: usize| {
            let (width, height) = (600, 300);
            let on = |x: usize, y: usize| (left..left + 180).contains(&x) && y > 50;
            let places = (0..height).flat_map(|y| (0..width).map(move |x| (x, y)));
            let value = |(x, y)| if on(x, y) { 160.0 } else { 40.0 };
            Gray {
                width,
                height,
                values: places.map(value).collect(),
            }
        };
        let moving = [picture(10), picture(410)];
        let plain = pick_plain_points(&picture(210), &moving, &[]);
        assert_eq!(plain.len(), 20);
    }

    #[test]
    fn a_small_part_gets_its_share_close_together() {
        // A large plain part goes with the first motor, and a small one below it with both.
        let picture = |large: usize, small: usize| {
            let (width, height) = (300, 200);
            let value = |x: usize, y: usize| match () {
                () if y > 20 && y < 120 && (large..large + 90).contains(&x) => 160.0,
                () if (130..155).contains(&y) && (small..small + 30).contains(&x) => 160.0,
                () => 40.0,
            };
            let places = (0..height).flat_map(|y| (0..width).map(move |x| (x, y)));
            Gray {
                width,
                height,
                values: places.map(|(x, y)| value(x, y)).collect(),
            }
        };
        let first = picture(100, 100);
        let moving = [
            picture(5, 60),
            picture(195, 140),
            picture(100, 60),
            picture(100, 140),
        ];
        let plain = pick_plain_points(&first, &moving, &[]);
        let small = plain.iter().filter(|[_, y]| *y > 125.0).count();
        assert!(
            (8..=2 * FAIR).contains(&small),
            "{small} of {}",
            plain.len()
        );
        assert!(plain.len() - small >= FAIR, "{small} of {}", plain.len());
    }
}
