//! Tells when contacts of the tip cannot show the axis that turns the part that touches.
//!
//! What goes in: the answer from the pictures, the part that touched and its movement to each
//! contact. What comes out: whether the axis direction of its joint must stay as the pictures
//! have it.
//!
//! When the tip lies near this axis, turning the joint hardly moves the tip. The spot on the tip
//! that touches is not known either, so the contacts say almost nothing about the axis. But the
//! solver can still tilt the axis a lot, at little cost in the pictures, to explain the errors
//! of other joints. The uncertainty of the pictures does not show this: they know such an axis
//! poorly, so by their numbers every fact seems to hold it. In a test, the last axis of an
//! industrial arm went from 9 to 23 degrees of error in this way.
//!
//! The rule is only for this one joint. A joint further down moves the whole part around, and
//! the same rule there took away gains that the contacts really give.

use crate::{Fit, result::anchor, wild_points::near_points};
use mechanism::far_point;
use nalgebra::{Isometry3, Point3};

/// Returns how far at most the tip is from the axis that turns `link`, at the contacts, in units
/// of the fit. The tip is the far end of the followed points. `motions` holds, for each contact,
/// how the part of a joint moved from the reference pose. `None` for a sliding joint, which moves
/// the tip as far as it goes, and for a part without points.
pub(crate) fn lever(
    fit: &Fit,
    link: usize,
    motions: impl Fn(usize) -> Vec<Isometry3<f64>>,
) -> Option<f64> {
    let axis = &fit.screws[link];
    if axis.slides() {
        return None;
    }
    let own = (0..fit.points.len()).filter(|&t| fit.structure.link_of_track[t] == Some(link));
    let points = near_points(
        own.filter_map(|track| Some((track, fit.points[track]?)))
            .collect(),
    );
    let before = anchor(fit, fit.structure.parent[link].unwrap_or(link));
    let tip = far_point(points.into_iter().map(|(_, point)| point), before)?;
    // The part that carries the joint takes its axis along.
    let carriers = fit.structure.parent[link].map(&motions);
    let at = |(contact, part): (usize, &Isometry3<f64>)| {
        let place: Point3<f64> = part * tip;
        let place = carriers
            .as_ref()
            .map_or(place, |carrier| carrier[contact].inverse() * place);
        axis.direction.cross(&(place - axis.through)).norm()
    };
    Some(motions(link).iter().enumerate().map(at).fold(0.0, f64::max))
}

/// The tilt (radians, 10 degrees) that the contacts must be able to show. The value was chosen
/// from tests: where the contacts gave a true gain, they missed the answer from the pictures by
/// at most 0.12 of the distance of the tip from the axis. Where they did harm, they missed by
/// 0.25 of it or more. The sine of 10 degrees, 0.17, lies between.
const HIDING_TILT: f64 = 0.175;

/// Returns whether a tilt of the axis by `HIDING_TILT` moves the tip less than the contacts miss
/// the answer from the pictures. `miss` is that usual miss, in units of the fit. What moves the
/// tip by less than this comes from somewhere else, so the contacts must not decide it.
pub(crate) fn is_hidden(lever: f64, miss: f64) -> bool {
    lever * HIDING_TILT.sin() < miss
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        Observations,
        fact::Fact,
        facts::{Facts, Pulls},
        init::fine_options,
        solver::{Options, solve},
        test_arm::{JOINTS, SPOT, arm, on_surface},
        touches::Touches,
        yardstick::Yardstick,
    };

    #[test]
    fn contacts_of_a_tip_on_an_axis_do_not_tilt_it() {
        // The last axis goes through the spot that touches, and the followed points lie along it.
        let mut truth = arm();
        let last = JOINTS - 1;
        let direction = truth.screws[last].direction.into_inner();
        truth.screws[last].through = SPOT - direction * 0.14;
        let through = truth.screws[last].through;
        let own = truth.points.iter_mut().skip(8 * last);
        for (number, point) in own.enumerate() {
            *point = Some(through + direction * 0.02 * number as f64);
        }
        let poses = on_surface(&truth, 16);
        // The model has another joint a little wrong, which the contacts must explain.
        let mut model = truth.clone();
        model.screws[2] = model.screws[2].adjusted([0.05, 0.05, 0.0, 0.0]);
        let yardstick = Yardstick::new(&model).unwrap();
        let touches = Touches::new(&model, last, &[0.0; JOINTS], &poses);
        let mut surface = Fact::surface(touches, 1.0, &model, &yardstick);
        surface.find_still(&model, &yardstick);
        let facts = Facts::new(vec![surface], Some(yardstick), Pulls::all(1.0));
        let seen = Observations {
            motors: vec![vec![0.0; JOINTS]],
            ..Default::default()
        };
        let options = Options {
            facts: Some(&facts),
            ..fine_options(0.4)
        };
        let after = solve(model.clone(), &seen, &options);
        let turned = |joint: usize| {
            after.screws[joint]
                .direction
                .angle(&model.screws[joint].direction)
        };
        assert!(turned(last) < 1e-6, "{}", turned(last).to_degrees());
        assert!(facts.sum_of_squares(&after) < 0.5 * facts.sum_of_squares(&model));
    }

    #[test]
    fn a_tip_on_the_axis_of_its_joint_hides_this_axis() {
        let mut fit = arm();
        let poses: Vec<Vec<f64>> = (1..9).map(|n| vec![0.1 * f64::from(n); JOINTS]).collect();
        let miss = 0.002;
        let still = |fit: &Fit| {
            let mut touches = Touches::new(fit, JOINTS - 1, &[0.0; JOINTS], &poses);
            touches.find_hidden(miss);
            touches.still().is_some()
        };
        assert!(!still(&fit));
        // A tool along the last axis.
        let axis = fit.screws[JOINTS - 1];
        let own = fit.points.iter_mut().skip(8 * (JOINTS - 1));
        for (number, point) in own.enumerate() {
            let along = axis.direction.into_inner() * 0.02 * number as f64;
            *point = Some(axis.through + along);
        }
        assert!(still(&fit));
    }
}
