//! Guesses where a lost point is from the points around it. Points close together
//! are usually on the same part of the arm, so the same small stretch and turn moves
//! them all.

use crate::flow::Patch;

/// A place in the first picture and the same place now.
pub(crate) type Pair = ([f32; 2], [f32; 2]);

/// Most neighbors that are looked at.
const NEIGHBORS: usize = 7;
/// With fewer neighbors than this, nothing can be said.
const FEWEST: usize = 4;
/// A neighbor farther than this in the first picture, in pixels, says little.
const FARTHEST: f32 = 60.0;
/// The neighbors must agree with their common motion to within this many pixels.
const AGREE: f32 = 2.5;

/// Says where the point that was at `start` in the first picture should be now, from the
/// points around it that were followed. `None` when too few neighbors agree.
pub(crate) fn guess(start: [f32; 2], followed: &[Pair]) -> Option<Patch> {
    let away = |place: &[f32; 2]| (place[0] - start[0]).hypot(place[1] - start[1]);
    let mut near: Vec<_> = followed
        .iter()
        .filter(|(then, _)| away(then) < FARTHEST)
        .collect();
    near.sort_by(|a, b| away(&a.0).total_cmp(&away(&b.0)));
    near.truncate(NEIGHBORS);
    // A point of another link among them spoils the motion, so the worst goes first.
    while near.len() >= FEWEST {
        let patch = common_motion(start, &near)?;
        let miss = |(then, now): &Pair| {
            let (x, y) = (then[0] - start[0], then[1] - start[1]);
            let [a, b, c, d] = patch.shape;
            let there = [
                patch.place[0] + a * x + b * y,
                patch.place[1] + c * x + d * y,
            ];
            (there[0] - now[0]).hypot(there[1] - now[1])
        };
        let misses = near.iter().map(|pair| miss(pair));
        let (worst, size) = misses.enumerate().max_by(|a, b| a.1.total_cmp(&b.1))?;
        if size < AGREE {
            return Some(patch);
        }
        near.remove(worst);
    }
    None
}

/// Turn, size and place that move the neighbors, by least squares. A free stretch
/// would need more neighbors than there are.
fn common_motion(start: [f32; 2], near: &[&Pair]) -> Option<Patch> {
    let count = near.len() as f32;
    let middle = |pick: fn(&Pair) -> [f32; 2]| {
        [0, 1].map(|axis| near.iter().map(|pair| pick(pair)[axis]).sum::<f32>() / count)
    };
    let (then, now) = (middle(|pair| pair.0), middle(|pair| pair.1));
    let (mut size, mut along, mut across) = (0.0, 0.0, 0.0);
    for (a, b) in near {
        let (ax, ay) = (a[0] - then[0], a[1] - then[1]);
        let (bx, by) = (b[0] - now[0], b[1] - now[1]);
        size += ax * ax + ay * ay;
        along += ax * bx + ay * by;
        across += ax * by - ay * bx;
    }
    if size < 1.0 {
        return None;
    }
    let (cos, sin) = (along / size, across / size);
    let (x, y) = (start[0] - then[0], start[1] - then[1]);
    Some(Patch {
        place: [now[0] + cos * x - sin * y, now[1] + sin * x + cos * y],
        shape: [cos, -sin, sin, cos],
    })
}

/// Neighbors that must keep their distance to a point.
const SUPPORT: usize = 2;
/// A distance may change by this share, when the surface turns, and by some pixels.
const TURNED: f32 = 0.25;
const LOOSE: f32 = 1.5;

/// Whether each point still keeps its distance to some of its nearest neighbors. One
/// that does not has slipped to something else. A point with few neighbors is believed.
pub(crate) fn supported(followed: &[Pair]) -> Vec<bool> {
    let distance = |a: &[f32; 2], b: &[f32; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
    let keeps = |(index, (then, now)): (usize, &Pair)| {
        let others = followed.iter().enumerate();
        let mut near: Vec<(f32, f32)> = others
            .filter(|(other, _)| *other != index)
            .map(|(_, (t, n))| (distance(then, t), distance(now, n)))
            .filter(|(before, _)| *before < FARTHEST)
            .collect();
        near.sort_by(|a, b| a.0.total_cmp(&b.0));
        near.truncate(NEIGHBORS);
        let agree = near
            .iter()
            .filter(|(before, after)| (after - before).abs() < TURNED * before + LOOSE);
        near.len() < FEWEST || agree.count() >= SUPPORT
    };
    followed.iter().enumerate().map(keeps).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_point_that_leaves_its_neighbors_is_not_supported() {
        let start = [[0.0, 9.0], [8.0, 1.0], [-7.0, 3.0], [2.0, -9.0], [9.0, 9.0]];
        let mut followed: Vec<Pair> = start.map(|[x, y]| ([x, y], [x + 30.0, y])).to_vec();
        followed.push(([1.0, 1.0], [12.0, 1.0]));
        assert_eq!(supported(&followed), [true, true, true, true, true, false]);
    }

    #[test]
    fn a_lost_point_is_placed_by_its_neighbors() {
        let (sin, cos) = 0.4_f32.sin_cos();
        let turn = |[x, y]: [f32; 2]| [30.0 + cos * x - sin * y, -5.0 + sin * x + cos * y];
        let around = [[0.0, 9.0], [8.0, 1.0], [-7.0, 3.0], [2.0, -9.0], [9.0, 9.0]];
        let mut followed: Vec<_> = around.iter().map(|place| (*place, turn(*place))).collect();
        // One neighbor lies on another link, which did not move.
        followed.push(([4.0, 4.0], [4.0, 4.0]));
        let patch = guess([1.0, 1.0], &followed).unwrap();
        let truth = turn([1.0, 1.0]);
        let miss = (patch.place[0] - truth[0]).hypot(patch.place[1] - truth[1]);
        assert!(miss < 0.01, "{patch:?}, not {truth:?}");
        assert!((patch.shape[2] - sin).abs() < 0.01);
    }

    #[test]
    fn neighbors_that_disagree_give_no_guess() {
        let followed = [
            ([0.0, 9.0], [50.0, 0.0]),
            ([8.0, 1.0], [-20.0, 3.0]),
            ([-7.0, 3.0], [0.0, 90.0]),
            ([2.0, -9.0], [7.0, -60.0]),
        ];
        assert_eq!(guess([1.0, 1.0], &followed), None);
        assert_eq!(guess([500.0, 1.0], &followed), None);
    }
}
