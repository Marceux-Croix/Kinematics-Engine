//! Puts the steps together: from outlines to one body for each part.

use crate::{
    carve::Looks,
    cover::{Capsule, cover},
    outline::Sight,
    parallel,
    size::machine_size,
    surface::Surface,
};
use mechanism::{GraphError, Mechanism};

/// The shape of one part, in its own frame and in the length unit of the model.
#[derive(Clone, Debug, PartialEq)]
pub struct Body {
    /// Index of the part in `Mechanism::links`.
    pub link: usize,
    /// Empty when the pictures cannot tell the shape: for the base, which looks like any other
    /// thing that stands still, for a part with too few points, and for a part behind a joint
    /// that is not learned.
    pub surface: Surface,
    /// Capsules that hold the whole solid. They can take the place of `Link::shape`. Those of
    /// the model when `surface` is empty.
    pub cover: Vec<Capsule>,
    /// The share of the surface that a camera saw past, from 0 to 1. Elsewhere the surface only
    /// marks the end of the search, and the real part is usually much smaller there.
    pub seen: f64,
}

/// Finds the shape of each part from the outlines of all cameras. The result has one body for
/// each link, in the same order.
pub fn bodies(mechanism: &Mechanism, sights: &[Sight]) -> Result<Vec<Body>, GraphError> {
    let size = machine_size(mechanism);
    let moving = moving_parts(mechanism)?;
    let looks = Looks::new(mechanism, sights)?;
    let solids = if size > 0.0 && !sights.is_empty() {
        looks.carve(&moving, size)
    } else {
        vec![]
    };
    let mut bodies: Vec<Body> = mechanism
        .links
        .iter()
        .enumerate()
        .map(|(link, part)| Body {
            link,
            surface: Surface::default(),
            cover: part.shape.clone(),
            seen: 0.0,
        })
        .collect();
    let made = parallel::each(&solids, |solid| {
        let solid = solid
            .as_ref()
            .filter(|solid| solid.kept().next().is_some())?;
        Some((Surface::around(solid), cover(solid), solid.seen_share()))
    });
    for (link, made) in moving.into_iter().zip(made) {
        if let Some((surface, cover, seen)) = made {
            bodies[link] = Body {
                link,
                surface,
                cover,
                seen,
            };
        }
    }
    Ok(bodies)
}

/// The parts that a chain of learned joints carries. The place of any other part in a picture
/// is not known.
fn moving_parts(mechanism: &Mechanism) -> Result<Vec<usize>, GraphError> {
    let mut parts = vec![];
    let mut known = vec![true; mechanism.links.len()];
    for id in mechanism.joints_from_root()? {
        let joint = &mechanism.joints[id.0];
        known[joint.child.0] =
            known[joint.parent.0] && joint.axis.is_known() && joint.origin.is_known();
        if known[joint.child.0] {
            parts.push(joint.child.0);
        }
    }
    parts.sort_unstable();
    Ok(parts)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_part_behind_an_unknown_joint_keeps_the_shape_of_the_model() {
        let mut arm = sim::so101().mechanism;
        arm.joints[3].axis.status = mechanism::Status::Unknown;
        assert_eq!(moving_parts(&arm).unwrap(), [1, 2, 3]);
        let bodies = bodies(&arm, &[]).unwrap();
        assert_eq!(bodies.len(), 7);
        assert_eq!(bodies[5].cover, arm.links[5].shape);
        assert!(bodies[5].surface.triangles.is_empty());
    }
}
