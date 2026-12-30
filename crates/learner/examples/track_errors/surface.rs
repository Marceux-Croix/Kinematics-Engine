//! The true surface of a simulated arm: where a line of sight meets it.

use nalgebra::{Isometry3, Point3, Vector3};
use sim::Mesh;

/// A place on the surface, in the frame of its link.
#[derive(Clone, Copy)]
pub struct Place {
    pub link: usize,
    pub point: Point3<f64>,
    /// Direction of the smooth surface there. It may point inward.
    pub normal: Vector3<f64>,
    /// Distance from the start of the ray, in lengths of its direction.
    pub distance: f64,
}

/// The first place where a ray in the root frame meets the arm.
pub fn first_hit(
    mesh: &Mesh,
    poses: &[Isometry3<f64>],
    eye: &Point3<f64>,
    ray: &Vector3<f64>,
) -> Option<Place> {
    let mut nearest: Option<Place> = None;
    for (link, (facets, pose)) in mesh.0.iter().zip(poses).enumerate() {
        let (eye, ray) = (pose.inverse() * eye, pose.inverse() * ray);
        for facet in facets {
            let [a, b, c] = facet.corners.map(|corner| corner.cast::<f64>());
            // The test of Moeller and Trumbore (1997).
            let (ab, ac) = (b - a, c - a);
            let across = ray.cross(&ac);
            let area = ab.dot(&across);
            if area.abs() < 1e-15 {
                continue;
            }
            let from = eye - a;
            let share_b = from.dot(&across) / area;
            let upright = from.cross(&ab);
            let share_c = ray.dot(&upright) / area;
            let distance = ac.dot(&upright) / area;
            let inside = share_b >= 0.0 && share_c >= 0.0 && share_b + share_c <= 1.0;
            let nearer = nearest.is_none_or(|place| distance < place.distance);
            if inside && distance > 1e-6 && nearer {
                let [na, nb, nc] = facet.normals.map(|normal| normal.cast::<f64>());
                let normal = na * (1.0 - share_b - share_c) + nb * share_b + nc * share_c;
                nearest = Some(Place {
                    link,
                    point: eye + ray * distance,
                    normal: normal.normalize(),
                    distance,
                });
            }
        }
    }
    nearest
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim::Facet;
    use std::sync::Arc;

    /// A triangle around the z axis at this height.
    fn sheet(height: f32) -> Facet {
        let corners = [[-1.0, -1.0], [2.0, -1.0], [-1.0, 2.0]];
        Facet {
            corners: corners.map(|[x, y]| Point3::new(x, y, height)),
            normals: [Vector3::z(); 3],
            color: [1.0; 3],
        }
    }

    #[test]
    fn the_nearest_link_is_hit_in_its_own_frame() {
        let mesh = Mesh(Arc::new(vec![vec![sheet(0.0)], vec![sheet(0.0)]]));
        let poses = [
            Isometry3::translation(0.0, 0.0, 5.0),
            Isometry3::translation(0.1, 0.0, 3.0),
        ];
        let look = |x: f64| first_hit(&mesh, &poses, &Point3::new(x, 0.0, 0.0), &Vector3::z());
        let place = look(0.0).unwrap();
        assert_eq!(place.link, 1);
        assert!((place.distance - 3.0).abs() < 1e-9);
        assert!((place.point - Point3::new(-0.1, 0.0, 0.0)).norm() < 1e-6);
        assert!(look(9.0).is_none());
    }
}
