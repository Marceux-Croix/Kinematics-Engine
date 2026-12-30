//! A few capsules that hold a whole solid, for quick contact checks.

use crate::solid::Solid;
use nalgebra::{Matrix3, Point3, Vector3};

/// A capsule: its two end points and its radius, as in `Link::shape`.
pub type Capsule = (Point3<f64>, Point3<f64>, f64);

/// Most capsules for one part. The planner compares every pair, so its time grows with the
/// square of this number.
const MOST: usize = 12;
/// Fewer capsules are better when they fill at most this many times the space of the best
/// choice.
const AS_GOOD: f64 = 1.03;
/// Places along the longest side of the box in which the filled space is measured.
const MEASURED: f64 = 40.0;
/// Places along each main direction where a piece can be split.
const CUTS: [f64; 3] = [0.33, 0.5, 0.67];

/// Some places and the capsule around them.
struct Piece {
    places: Vec<Point3<f64>>,
    capsule: Capsule,
    /// Volume of the capsule that holds nothing.
    waste: f64,
}

/// Capsules that together hold every cube of the solid. Each cube is whole inside one of them.
pub(crate) fn cover(solid: &Solid) -> Vec<Capsule> {
    let step = solid.grid.step;
    let places: Vec<_> = solid.kept().map(|at| solid.grid.middle(at)).collect();
    if places.is_empty() {
        return vec![];
    }
    let mut pieces = vec![Piece::around(places, step)];
    let mut choices = vec![vec![pieces[0].capsule]];
    while pieces.len() < MOST {
        // The piece with the most empty space goes first. A single split may save nothing,
        // because the halves overlap, but the next ones do.
        let worst = (0..pieces.len()).max_by(|&a, &b| pieces[a].waste.total_cmp(&pieces[b].waste));
        let halves = worst.and_then(|worst| Some((worst, pieces[worst].split(step)?)));
        let Some((worst, halves)) = halves else {
            break;
        };
        pieces.swap_remove(worst);
        pieces.extend(halves);
        choices.push(pieces.iter().map(|piece| piece.capsule).collect());
    }
    let filled: Vec<f64> = choices
        .iter()
        .map(|choice| filled(choice, &choices[0][0]))
        .collect();
    let least = filled.iter().copied().fold(f64::INFINITY, f64::min);
    let good = filled.iter().position(|&filled| filled <= AS_GOOD * least);
    choices.swap_remove(good.unwrap_or(0))
}

/// The space that some capsules fill together, counted in places of a lattice around `all`.
fn filled(capsules: &[Capsule], (start, end, radius): &Capsule) -> f64 {
    let wide = Vector3::repeat(*radius);
    let (low, high) = (start.inf(end) - wide, start.sup(end) + wide);
    let step = (high - low).max() / MEASURED;
    let counts = [0, 1, 2].map(|axis| ((high[axis] - low[axis]) / step) as usize + 1);
    let lattice = (0..counts.iter().product::<usize>()).map(|at| {
        let cell = [
            at % counts[0],
            at / counts[0] % counts[1],
            at / counts[0] / counts[1],
        ];
        low + Vector3::from(cell.map(|side| side as f64 * step))
    });
    lattice
        .filter(|place| capsules.iter().any(|capsule| holds(capsule, place)))
        .count() as f64
}

/// Whether a place is in the capsule.
fn holds((start, end, radius): &Capsule, place: &Point3<f64>) -> bool {
    let along = end - start;
    let share = (place - start).dot(&along) / along.norm_squared().max(1e-18);
    (place - (start + along * share.clamp(0.0, 1.0))).norm() <= *radius
}

impl Piece {
    fn around(places: Vec<Point3<f64>>, step: f64) -> Self {
        let capsules = main_directions(&places).map(|along| capsule(&places, along, step));
        let capsule = capsules
            .into_iter()
            .min_by(|a, b| volume(a).total_cmp(&volume(b)))
            .expect("there are three directions");
        Self {
            waste: volume(&capsule) - places.len() as f64 * step.powi(3),
            capsule,
            places,
        }
    }

    /// The best way to cut the piece in two. `None` when it has no extent.
    fn split(&self, step: f64) -> Option<[Self; 2]> {
        let cuts = main_directions(&self.places).into_iter().flat_map(|along| {
            let [low, high] = extent(&self.places, &along);
            CUTS.map(|share| (along, low + share * (high - low)))
        });
        let halves = cuts.filter_map(|(along, at)| {
            let below = |place: &Point3<f64>| place.coords.dot(&along) < at;
            let (one, other): (Vec<_>, Vec<_>) = self.places.iter().partition(|p| below(p));
            let some = !one.is_empty() && !other.is_empty();
            some.then(|| [one, other].map(|places| Self::around(places, step)))
        });
        let waste = |halves: &[Self; 2]| halves[0].waste + halves[1].waste;
        halves.min_by(|a, b| waste(a).total_cmp(&waste(b)))
    }
}

/// The three directions in which the places spread, square to each other.
fn main_directions(places: &[Point3<f64>]) -> [Vector3<f64>; 3] {
    let count = places.len() as f64;
    let middle = places.iter().map(|p| p.coords).sum::<Vector3<f64>>() / count;
    let spread = places.iter().fold(Matrix3::zeros(), |sum, place| {
        let away = place.coords - middle;
        sum + away * away.transpose()
    });
    let axes = spread.symmetric_eigen().eigenvectors;
    [0, 1, 2].map(|axis| axes.column(axis).into_owned())
}

/// The lowest and the highest place along a direction.
fn extent(places: &[Point3<f64>], along: &Vector3<f64>) -> [f64; 2] {
    let ends = [f64::INFINITY, f64::NEG_INFINITY];
    places.iter().fold(ends, |[low, high], place| {
        let at = place.coords.dot(along);
        [low.min(at), high.max(at)]
    })
}

/// The thinnest capsule along a direction that holds the cubes around all places.
fn capsule(places: &[Point3<f64>], along: Vector3<f64>, step: f64) -> Capsule {
    let side = along.cross(&Vector3::x());
    let side = side
        .try_normalize(0.1)
        .unwrap_or_else(|| along.cross(&Vector3::y()).normalize());
    let other = along.cross(&side);
    let [u, v] = [side, other].map(|axis| extent(places, &axis).iter().sum::<f64>() / 2.0);
    let line = side * u + other * v;
    let away = |place: &Point3<f64>| {
        let offset = place.coords - line;
        (offset - along * offset.dot(&along)).norm_squared()
    };
    let radius = places.iter().map(away).fold(0.0, f64::max).sqrt();
    // A place is inside the round end when the end point is near enough.
    let mut ends = [f64::INFINITY, f64::NEG_INFINITY];
    for place in places {
        let at = place.coords.dot(&along);
        let round = (radius * radius - away(place)).max(0.0).sqrt();
        ends = [ends[0].min(at + round), ends[1].max(at - round)];
    }
    if ends[0] > ends[1] {
        ends = [(ends[0] + ends[1]) / 2.0; 2];
    }
    let [start, end] = ends.map(|at| Point3::from(line + along * at));
    // Half of the longest line through a cube, and a little for rounding errors.
    let cube = 0.5 * 3.0_f64.sqrt() * step * (1.0 + 1e-6);
    (start, end, radius + cube)
}

fn volume((start, end, radius): &Capsule) -> f64 {
    let length = (end - start).norm();
    std::f64::consts::PI * radius * radius * (length + 4.0 / 3.0 * radius)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::solid::tests::solid;

    #[test]
    fn every_cube_is_whole_inside_one_capsule() {
        // An angle with a thick foot.
        let solid = solid(30, |[x, y, z]| {
            let foot = x < 12 && y < 9 && z < 9;
            let upright = x < 5 && y < 5;
            let across = z > 25 && y < 5;
            foot || upright || across
        });
        let capsules = cover(&solid);
        assert!((2..=MOST).contains(&capsules.len()));
        for at in solid.kept() {
            let middle = solid.grid.middle(at);
            let whole = |capsule: &Capsule| {
                (0..8).all(|corner| {
                    let side = |bit: usize| if corner >> bit & 1 == 1 { 0.5 } else { -0.5 };
                    holds(capsule, &(middle + Vector3::new(side(0), side(1), side(2))))
                })
            };
            assert!(capsules.iter().any(whole), "{middle}");
        }
        // The space in the angle stays free.
        let free = Point3::new(18.0, 2.0, 14.0);
        assert!(!capsules.iter().any(|capsule| holds(capsule, &free)));
    }
}
