//! Knows what is special about a closed ring of parts that all turn about parallel axes.
//!
//! Such a machine moves in a plane. A camera that looks nearly straight at the plane hardly
//! shows how the plane is tilted, and it shows the lens poorly. Both errors turn or stretch the
//! whole machine together. They hardly change how far each joint turns. So for a flat ring the
//! shared tilt is measured on its own, and a second calculation with a usual lens shows
//! whether the lens matters.

use crate::{
    Fit, Observations,
    far_view::{USUAL, with_usual_lens},
    solver::{Free, Options, solve},
};
use mechanism::JointKind;
use nalgebra::Isometry3;

/// Axes that differ by less than this (radians, 1 degree) count as parallel.
const PARALLEL: f64 = 0.0175;

/// Returns whether the machine is one closed ring, or several, in which every joint turns and
/// all axes are parallel.
pub(crate) fn is_flat_ring(fit: &Fit) -> bool {
    let Some(first) = fit.screws.first() else {
        return false;
    };
    let is_parallel = |angle: f64| angle.min(std::f64::consts::PI - angle) < PARALLEL;
    !fit.pins.is_empty()
        && fit.screws.iter().all(|screw| {
            screw.kind == JointKind::Rotating
                && is_parallel(screw.direction.angle(&first.direction))
        })
}

/// Returns the machine solved again with a usual lens that is held still. When it agrees with
/// the answer, the lens does not matter for the answer.
pub(crate) fn seen_through_usual_lens(fit: &Fit, seen: &Observations, options: &Options) -> Fit {
    let options = Options {
        free: Free::EverythingButLenses,
        ..*options
    };
    solve(with_usual_lenses(fit), seen, &options)
}

/// Gives every camera a usual lens, and puts it at the distance at which that lens shows the
/// machine in the same size.
fn with_usual_lenses(fit: &Fit) -> Fit {
    let mut fit = with_usual_lens(fit);
    fit.covariance = None;
    let depths: Vec<f64> = fit
        .to_camera
        .iter()
        .map(|camera| depth(&fit, camera))
        .collect();
    for (camera, depth) in depths.into_iter().enumerate().skip(1) {
        let lens = &mut fit.lenses[camera];
        let usual = USUAL * 2.0 * lens.center[0];
        fit.to_camera[camera].translation.z += depth * (usual / lens.focal - 1.0);
        lens.focal = usual;
    }
    fit
}

/// Returns the mean distance of the points from a camera, along its line of sight.
fn depth(fit: &Fit, to_camera: &Isometry3<f64>) -> f64 {
    let points = fit.points.iter().flatten();
    let depths: Vec<f64> = points.map(|point| (to_camera * point).z).collect();
    depths.iter().sum::<f64>() / depths.len().max(1) as f64
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Pin, Screw, Structure, init::blank_fit};
    use nalgebra::{Point3, Unit, Vector3};

    fn ring(tilt: f64, kind: JointKind) -> Fit {
        let structure = Structure {
            parent: vec![None, Some(0), None],
            link_of_track: vec![],
            kinds: vec![JointKind::Rotating, JointKind::Rotating, kind],
            drives: vec![vec![(0, 1.0)], vec![], vec![]],
            notes: vec![None],
        };
        let seen = Observations {
            picture_sizes: vec![[1280.0, 720.0]],
            motors: vec![vec![0.0]],
            tracks: vec![],
        };
        let mut fit = blank_fit(&seen, &structure, 0.95, false, 0.4);
        fit.screws[2].direction = Unit::new_normalize(Vector3::new(tilt, 0.0, -1.0));
        fit.pins = vec![Pin {
            links: [Some(1), Some(2)],
            axis: Screw {
                kind: JointKind::Rotating,
                direction: Vector3::z_axis(),
                through: Point3::origin(),
            },
        }];
        fit
    }

    #[test]
    fn a_ring_is_flat_when_all_its_joints_turn_about_parallel_axes() {
        // An axis that points the other way is parallel too.
        assert!(is_flat_ring(&ring(0.0, JointKind::Rotating)));
        assert!(!is_flat_ring(&ring(0.1, JointKind::Rotating)));
        assert!(!is_flat_ring(&ring(0.0, JointKind::Sliding)));
    }

    #[test]
    fn a_chain_without_a_pin_is_no_ring() {
        let mut open = ring(0.0, JointKind::Rotating);
        open.pins.clear();
        assert!(!is_flat_ring(&open));
    }
}
