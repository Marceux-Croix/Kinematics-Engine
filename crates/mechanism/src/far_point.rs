//! The far end of a set of points: where a part reaches to, seen from a given place.

use nalgebra::Point3;

/// Another point must be this near, as a multiple of the usual distance of the points from their
/// middle. The points of a thin end lie farther apart than the others: the sharp tip of a
/// simulated tool had its neighbor at 1.14 times this distance.
const NEIGHBOR: f64 = 2.0;

/// Returns the point farthest from `from` that does not stand alone (`NEIGHBOR`). So a single
/// wrong point far away does not decide the answer, and a sharp tip still counts, which a mean
/// of the farthest points would cut off. Without such a point it is the farthest one. `None` without points.
pub fn far_point(
    points: impl IntoIterator<Item = Point3<f64>>,
    from: Point3<f64>,
) -> Option<Point3<f64>> {
    let mut points: Vec<Point3<f64>> = points.into_iter().collect();
    let away = |point: &Point3<f64>| (point - from).norm_squared();
    points.sort_by(|a, b| away(b).total_cmp(&away(a)));
    let farthest = *points.first()?;
    // For each coordinate the middle value, which wrong points hardly move.
    let middle: [f64; 3] = std::array::from_fn(|axis| median(points.iter().map(|p| p[axis])));
    let spread = median(points.iter().map(|p| (p - Point3::from(middle)).norm()));
    let has_neighbor = |&(at, point): &(usize, &Point3<f64>)| {
        let mut others = points.iter().enumerate().filter(|(other, _)| *other != at);
        others.any(|(_, other)| (other - point).norm() <= NEIGHBOR * spread)
    };
    let found = points.iter().enumerate().find(has_neighbor);
    Some(found.map_or(farthest, |(_, point)| *point))
}

/// Returns the middle value of at least one number.
fn median(values: impl Iterator<Item = f64>) -> f64 {
    let mut values: Vec<f64> = values.collect();
    values.sort_by(f64::total_cmp);
    values[values.len() / 2]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_wrong_point_does_not_decide_the_end() {
        let rod = (0..=10).map(|n| Point3::new(0.0, 0.0, 0.01 * f64::from(n)));
        let wrong = Point3::new(0.4, 0.0, 0.2);
        let end = far_point(rod.chain([wrong]), Point3::new(0.0, 0.0, -0.1)).unwrap();
        assert_eq!(end, Point3::new(0.0, 0.0, 0.1));
        assert_eq!(far_point([wrong], Point3::origin()), Some(wrong));
        assert_eq!(far_point([], Point3::origin()), None);
    }
}
