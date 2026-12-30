//! Puts the found shapes into the model of the machine.

use crate::bodies::Body;
use mechanism::Mechanism;

/// Gives each link its found shape. A link whose surface is empty gets none, so that no old
/// shape stays.
pub fn attach(mechanism: &mut Mechanism, bodies: Vec<Body>) {
    for found in bodies {
        let known = !found.surface.triangles.is_empty();
        mechanism.links[found.link].body = known.then_some(mechanism::Body {
            corners: found.surface.corners,
            triangles: found.surface.triangles,
            seen: found.surface.seen,
            capsules: found.cover,
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::surface::Surface;
    use nalgebra::Point3;

    #[test]
    fn a_link_gets_its_shape_and_an_empty_one_is_removed() {
        let mut arm = sim::so101().mechanism;
        arm.links[0].body = Some(mechanism::Body::default());
        let corners = [[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
        let surface = Surface {
            corners: corners.map(Point3::from).to_vec(),
            triangles: vec![[0, 1, 2], [0, 2, 1]],
            seen: vec![true, false],
        };
        let cover = vec![(Point3::origin(), Point3::new(0.5, 0.5, 0.0), 1.0)];
        let body = |link, surface: &Surface| Body {
            link,
            surface: surface.clone(),
            cover: cover.clone(),
            seen: 0.5,
        };
        let found = vec![body(0, &Surface::default()), body(2, &surface)];
        attach(&mut arm, found);
        assert!(arm.links[0].body.is_none());
        let kept = arm.links[2].body.as_ref().unwrap();
        assert_eq!(kept.triangles, surface.triangles);
        assert_eq!(kept.seen, surface.seen);
        assert_eq!(kept.capsules, cover);
        arm.validate().unwrap();
    }
}
