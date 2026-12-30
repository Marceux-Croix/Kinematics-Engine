//! The rough shape of a link: a few rods with round ends.

use mechanism::{Learned, far_point};
use nalgebra::{Point3, Vector3};

/// Returns a rough shape of a link: capsules (rods with round ends) from its joint to each next
/// joint. When no joint follows, one capsule reaches to the far end of the points, seen from
/// `before`, the joint that carries the part (in the frame of the link). The direction of the
/// mean of the points would not do: it is arbitrary for a part that lies along the axis of its
/// own joint, or whose joint is near the middle of its points. Each capsule has its two ends and
/// its radius, which is the usual distance of the points from the line of the rod. Empty for a
/// link without points.
pub(crate) fn rough_shape(
    points: &[Learned<Point3<f64>>],
    mut ends: Vec<Point3<f64>>,
    before: Point3<f64>,
) -> Vec<(Point3<f64>, Point3<f64>, f64)> {
    let start = Point3::origin();
    if points.is_empty() {
        return vec![];
    }
    if ends.is_empty() {
        ends.extend(far_point(points.iter().map(|p| p.value), before));
    }
    ends.into_iter()
        .map(|end| {
            let along = (end - start).try_normalize(1e-9).unwrap_or(Vector3::z());
            let mut away: Vec<f64> = points
                .iter()
                .map(|p| (p.value.coords - along * p.value.coords.dot(&along)).norm())
                .collect();
            away.sort_by(f64::total_cmp);
            (start, end, away[away.len() / 2])
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_tool_along_the_axis_of_its_joint_ends_at_its_tip() {
        // A tool of 14 cm that narrows to a point, with the joint near the middle of its points.
        let points: Vec<_> = (0..=14)
            .map(|n| {
                let (sin, cos) = (2.4 * f64::from(n)).sin_cos();
                let wide = 0.02 * f64::from(14 - n) / 14.0;
                let height = 0.01 * f64::from(n) - 0.07;
                let place = Point3::new(wide * cos, wide * sin, height);
                Learned::estimated(place, 0.0)
            })
            .collect();
        let shape = rough_shape(&points, vec![], Point3::new(0.0, 0.0, -0.3));
        let tip = Point3::new(0.0, 0.0, 0.07);
        let end = shape[0].1;
        assert!((end - tip).norm() < 0.015, "{end}");
    }
}
