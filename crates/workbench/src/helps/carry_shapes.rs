//! Carries the solid shapes of the parts over to a new model. The pictures that they came from
//! are not stored, so after a restart no new shapes can be made.

use super::{carry::Placement, numbers::number_in};
use mechanism::{Body, Mechanism, link_poses};
use nalgebra::Point3;

/// Gives each part of `new` without a solid shape the one that it had in `old`. The start pose
/// of the learning is the same in both, so it tells where each shape belongs.
pub fn shapes(old: &Mechanism, from: &Placement, new: &mut Mechanism, to: &Placement) {
    let at_start = |model: &Mechanism| link_poses(model, &vec![0.0; model.joints.len()]);
    let (Ok(before), Ok(now)) = (at_start(old), at_start(new)) else {
        return;
    };
    let scale = from.scale_to(to);
    for j in 0..new.joints.len() {
        let Some(i) = number_in(new, old, j) else {
            continue;
        };
        let (link, was) = (new.joints[j].child.0, old.joints[i].child.0);
        let (None, Some(body)) = (&new.links[link].body, &old.links[was].body) else {
            continue;
        };
        let moved = |place: &Point3<f64>| {
            now[link].inverse_transform_point(&from.moved(to, before[was] * place))
        };
        let capsules = body.capsules.iter();
        new.links[link].body = Some(Body {
            corners: body.corners.iter().map(moved).collect(),
            triangles: body.triangles.clone(),
            seen: body.seen.clone(),
            capsules: capsules
                .map(|(start, end, radius)| (moved(start), moved(end), radius * scale))
                .collect(),
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::Isometry3;

    #[test]
    fn a_shape_keeps_its_place_on_the_machine_in_a_new_unit() {
        let mut old = sim::design_by_name("desktop").unwrap().mechanism;
        let body = |place: Point3<f64>| Body {
            corners: vec![place],
            capsules: vec![(place, place, 0.02)],
            ..Body::default()
        };
        let place = Point3::new(0.01, 0.02, 0.03);
        old.links[3].body = Some(body(place));
        old.links[4].body = Some(body(place));
        let mut new = old.clone();
        for joint in &mut new.joints {
            joint.origin.value.translation.vector *= 2.0;
        }
        let kept = body(Point3::origin());
        (new.links[3].body, new.links[4].body) = (None, Some(kept.clone()));
        let placement = |scale: f64| Placement {
            cameras: vec![Some(Isometry3::identity())],
            points: vec![Some(Point3::origin()), Some(Point3::new(0.0, 0.0, scale))],
        };
        shapes(&old, &placement(1.0), &mut new, &placement(2.0));
        let moved = new.links[3].body.as_ref().unwrap();
        assert!((moved.corners[0] - place * 2.0).norm() < 1e-9);
        assert!((moved.capsules[0].2 - 0.04).abs() < 1e-12);
        // A part that has a new shape keeps it.
        assert_eq!(new.links[4].body, Some(kept));
    }
}
