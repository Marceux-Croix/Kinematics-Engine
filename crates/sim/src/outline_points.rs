//! The places of a link that can touch a flat thing first: the corners of its outer shape that
//! are the farthest in some direction.

use crate::ArmDesign;
use nalgebra::{Point3, Vector3};
use std::collections::BTreeSet;

/// Directions that are tried. Two neighbors are about 6 degrees apart.
const DIRECTIONS: usize = 1200;

/// A place on a link, in the frame of the link, with the radius of a ball around it.
#[derive(Clone, Copy, Debug)]
pub(crate) struct OutlinePoint {
    pub place: Point3<f64>,
    pub radius: f64,
}

/// Returns the outline points of each link: from its true shape, or from its rounded bars.
pub(crate) fn outline_points(design: &ArmDesign) -> Vec<Vec<OutlinePoint>> {
    let Some(mesh) = &design.mesh else {
        let ends = |&(start, end, radius): &(Point3<f64>, Point3<f64>, f64)| {
            [start, end].map(|place| OutlinePoint { place, radius })
        };
        let links = design.mechanism.links.iter();
        return links
            .map(|link| link.shape.iter().flat_map(ends).collect())
            .collect();
    };
    let of_link = |facets: &Vec<crate::Facet>| {
        let corners: Vec<Point3<f64>> = facets
            .iter()
            .flat_map(|facet| facet.corners.map(|corner| corner.cast()))
            .collect();
        let farthest = |way: Vector3<f64>| {
            let along = |corner: usize| corners[corner].coords.dot(&way);
            (0..corners.len()).max_by(|&a, &b| along(a).total_cmp(&along(b)))
        };
        let kept: BTreeSet<usize> = directions().filter_map(farthest).collect();
        let point = |corner: usize| OutlinePoint {
            place: corners[corner],
            radius: 0.0,
        };
        kept.into_iter().map(point).collect()
    };
    mesh.0.iter().map(of_link).collect()
}

/// Directions that cover a ball evenly.
fn directions() -> impl Iterator<Item = Vector3<f64>> {
    let golden = std::f64::consts::PI * (3.0 - 5.0_f64.sqrt());
    (0..DIRECTIONS).map(move |number| {
        let z = 1.0 - (2.0 * number as f64 + 1.0) / DIRECTIONS as f64;
        let (sin, cos) = (golden * number as f64).sin_cos();
        let level = (1.0 - z * z).sqrt();
        Vector3::new(level * cos, level * sin, z)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{desktop_arm, so101};

    #[test]
    fn few_corners_reach_as_far_as_the_whole_shape() {
        let design = so101();
        let points = outline_points(&design);
        let way = Vector3::new(0.3, -0.5, 0.8).normalize();
        for (facets, points) in design.mesh.as_ref().unwrap().0.iter().zip(&points) {
            let corners = facets.iter().flat_map(|facet| facet.corners);
            let all = corners.map(|corner| corner.cast::<f64>().coords.dot(&way));
            let own = points.iter().map(|point| point.place.coords.dot(&way));
            let miss = all.fold(f64::MIN, f64::max) - own.fold(f64::MIN, f64::max);
            assert!((0.0..2e-4).contains(&miss), "{miss}");
            assert!(points.len() < 600);
        }
    }

    #[test]
    fn a_machine_without_a_true_shape_has_the_ends_of_its_bars() {
        assert!(
            outline_points(&desktop_arm())
                .iter()
                .all(|link| link.len() == 2)
        );
    }
}
