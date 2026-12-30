//! Capsules (cylinders with round ends) that cover the points seen on one part. The
//! model's own capsules only join the joints of a part, and much of a real part lies
//! outside them. A part with a solid shape has better capsules, which hold the whole shape.

use mechanism::Link;
use nalgebra::Point3;

/// A capsule: its two end points and its radius.
pub type Capsule = (Point3<f64>, Point3<f64>, f64);

/// Most capsules for one part.
const PIECES: usize = 12;
/// Fewer points than this say nothing about the shape.
const FEWEST_POINTS: usize = 4;
/// A point this many times farther out than nine of ten others is a tracking error.
const STRAY: f64 = 1.3;

/// The capsules that stand for the part in a contact check.
pub fn cover(link: &Link) -> Vec<Capsule> {
    match &link.body {
        Some(body) if !body.capsules.is_empty() => solid(link, &body.capsules),
        _ => bars(link),
    }
}

/// The capsules of the solid shape, and more for the points outside them. Here a point far away
/// also counts, because the shape already holds every usual point.
fn solid(link: &Link, capsules: &[Capsule]) -> Vec<Capsule> {
    let outside = |reach: &Reach| {
        let near = |(a, b, radius): &Capsule| {
            (reach.point - nearest(&reach.point, a, b)).norm() <= *radius
        };
        !capsules.iter().any(near)
    };
    let mut points: Vec<Reach> = link
        .points
        .iter()
        .filter_map(|point| Reach::new(point.value, capsules))
        .filter(outside)
        .collect();
    points.sort_by(|a, b| a.length().total_cmp(&b.length()));
    let more = groups(&points);
    let more = more.iter().map(|group| around(group));
    capsules.iter().copied().chain(more).collect()
}

/// The capsules between the joints, and one more from them to each group of points outside them.
pub fn bars(link: &Link) -> Vec<Capsule> {
    let mut points: Vec<Reach> = link
        .points
        .iter()
        .filter_map(|point| Reach::new(point.value, &link.shape))
        .collect();
    if points.len() < FEWEST_POINTS {
        return link.shape.clone();
    }
    points.sort_by(|a, b| a.length().total_cmp(&b.length()));
    let usual = points[(points.len() - 1) * 9 / 10].length();
    points.retain(|point| point.length() <= STRAY * usual);

    let core = 0.5 * points[points.len() / 2].length();
    let thin = link.shape.iter().map(|(a, b, r)| (*a, *b, r.min(core)));
    thin.chain(groups(&points).iter().map(|group| around(group)))
        .collect()
}

/// A seen point and the nearest place on the lines between the joints.
#[derive(Clone, Copy)]
struct Reach {
    point: Point3<f64>,
    root: Point3<f64>,
}

impl Reach {
    /// Pairs a point with the nearest place on any capsule's middle line. `None` when
    /// `shape` is empty.
    fn new(point: Point3<f64>, shape: &[Capsule]) -> Option<Self> {
        let roots = shape.iter().map(|(a, b, _)| nearest(&point, a, b));
        let root = roots.min_by(|a, b| (a - point).norm().total_cmp(&(b - point).norm()))?;
        Some(Self { point, root })
    }

    /// Distance from the point to that place.
    fn length(&self) -> f64 {
        (self.point - self.root).norm()
    }
}

/// Splits the points into at most `PIECES` groups, as small as that number allows.
/// The first point of each group is its middle.
fn groups(points: &[Reach]) -> Vec<Vec<Reach>> {
    let Some(farthest) = points.last() else {
        return vec![];
    };
    let mut middles = vec![*farthest];
    let near = |point: &Reach, middles: &[Reach]| {
        let distances = middles.iter().map(|m| (m.point - point.point).norm());
        distances
            .enumerate()
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .unwrap_or((0, 0.0))
    };
    while middles.len() < PIECES.min(points.len()) {
        let distance = |point: &&Reach| near(point, &middles).1;
        let Some(farthest) = points
            .iter()
            .max_by(|a, b| distance(a).total_cmp(&distance(b)))
        else {
            break;
        };
        middles.push(*farthest);
    }
    let mut groups: Vec<Vec<Reach>> = middles.iter().map(|middle| vec![*middle]).collect();
    for point in points {
        groups[near(point, &middles).0].push(*point);
    }
    groups
}

/// Returns a capsule around one group, from the joint line to the group's first point,
/// wide enough for all its points.
fn around(group: &[Reach]) -> Capsule {
    let middle = group[0];
    let away =
        |reach: &Reach| (reach.point - nearest(&reach.point, &middle.root, &middle.point)).norm();
    let radius = group.iter().map(away).fold(0.0, f64::max);
    (middle.root, middle.point, radius)
}

/// Returns the place on the segment from `start` to `end` that is nearest to `point`.
fn nearest(point: &Point3<f64>, start: &Point3<f64>, end: &Point3<f64>) -> Point3<f64> {
    let along = end - start;
    let at = (point - start).dot(&along) / along.norm_squared().max(1e-18);
    start + along * at.clamp(0.0, 1.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use mechanism::Learned;

    fn part(points: &[[f64; 3]]) -> Link {
        Link {
            name: "part".into(),
            points: points
                .iter()
                .map(|&p| Learned::estimated(p.into(), 0.0))
                .collect(),
            shape: vec![(Point3::origin(), Point3::new(0.0, 0.0, 1.0), 0.05)],
            body: None,
            weight: None,
        }
    }

    fn inside(point: [f64; 3], capsules: &[Capsule]) -> bool {
        let point = Point3::from(point);
        let away = |(a, b, r): &Capsule| (point - nearest(&point, a, b)).norm() - r;
        capsules.iter().any(|capsule| away(capsule) < 1e-9)
    }

    /// Points on a box that lies beside the line between the joints.
    fn beside() -> Vec<[f64; 3]> {
        (0..60)
            .map(|n| {
                let [x, y, z] = [n % 5, (n / 5) % 3, n / 15].map(f64::from);
                [0.1 + 0.02 * x, 0.05 * y - 0.05, 0.2 * z]
            })
            .collect()
    }

    #[test]
    fn every_seen_point_is_covered_and_free_space_stays_free() {
        let points = beside();
        let capsules = cover(&part(&points));
        assert!(points.iter().all(|&point| inside(point, &capsules)));
        assert!(!inside([-0.15, 0.0, 0.5], &capsules));
        assert!(!inside([0.3, 0.0, 0.5], &capsules));
    }

    #[test]
    fn a_tracking_error_far_away_adds_nothing() {
        let mut points = beside();
        points.push([3.0, 0.0, 0.5]);
        assert!(!inside([1.5, 0.0, 0.5], &cover(&part(&points))));
    }

    #[test]
    fn a_solid_shape_takes_the_place_of_the_bars_and_no_point_is_lost() {
        let mut link = part(&beside());
        let solid = vec![(
            Point3::new(0.15, 0.0, 0.0),
            Point3::new(0.15, 0.0, 0.7),
            0.1,
        )];
        link.body = Some(mechanism::Body {
            capsules: solid.clone(),
            ..Default::default()
        });
        assert_eq!(cover(&link), solid);
        let outside = [[0.3, 0.0, 0.2], [0.15, -0.2, 0.6], [3.0, 0.0, 0.5]];
        let more = outside.map(|point| Learned::estimated(point.into(), 0.0));
        link.points.extend(more);
        let capsules = cover(&link);
        assert_eq!(capsules[..1], solid);
        assert!(outside.iter().all(|&point| inside(point, &capsules)));
        assert!(!inside([0.0, 0.0, 0.5], &capsules));
        // A body without capsules says nothing.
        link.body = Some(mechanism::Body::default());
        let bars = cover(&link);
        link.body = None;
        assert_eq!(bars, cover(&link));
    }

    #[test]
    fn a_part_without_points_keeps_its_own_capsules() {
        let bare = part(&[]);
        assert_eq!(cover(&bare), bare.shape);
    }
}
