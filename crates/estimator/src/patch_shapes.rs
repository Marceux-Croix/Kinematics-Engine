//! Calculates how the picture around each point turns and stretches when its link moves.
//!
//! What goes in: a fit, and the shapes that the tracker measured, each in one picture. What
//! comes out: for each point the shapes of one small flat piece of surface that moves with its
//! link. Only the tilt of the piece is unknown, and all pictures of the point share it. The
//! result is therefore more exact than a shape that was measured in one picture.

use crate::{
    Fit, Observations,
    residuals::{Motions, pixel_by_position},
};
use nalgebra::{Isometry3, Matrix2, Matrix3x2, Point3, RowVector2, Vector2};

/// The turn and stretch of a patch between the first picture and a later one, as
/// `[a, b, c, d]`: the offset `(x, y)` from its center goes to `(a x + b y, c x + d y)`.
pub type PatchShape = [f64; 4];

/// Usual error of a number in a measured shape.
const SHAPE_ERROR: f64 = 0.1;
/// Usual tilt of a surface: the share by which its distance changes from one pixel to the next.
const USUAL_TILT: f64 = 2e-3;
/// Rounds in which measured shapes that do not fit lose their weight.
const ROUNDS: usize = 5;

/// Returns the shape for each track and pose, or `None` where the fit does not place the point.
/// `measured` has one entry for each track, with one for each pose. The fit may be older than the
/// observations: a track that it does not know gets no shapes.
pub fn patch_shapes(
    fit: &Fit,
    seen: &Observations,
    measured: &[Vec<Option<PatchShape>>],
) -> Vec<Vec<Option<PatchShape>>> {
    // The fit counts joints, not motors.
    let seen = &fit.structure.as_joints(seen);
    let motions = Motions::new(fit, seen);
    let of_track = |(track, measured): (usize, &Vec<Option<PatchShape>>)| {
        let views = views(fit, seen, &motions, track);
        let tilt = tilt(&views, measured);
        let shape = |view: &Option<View>| {
            let shape = view.as_ref()?.shape(&tilt);
            Some([shape.m11, shape.m12, shape.m21, shape.m22])
        };
        views.iter().map(shape).collect()
    };
    measured.iter().enumerate().map(of_track).collect()
}

/// How a patch looks in one pose, for any tilt of the surface.
struct View {
    /// The shape of a surface whose points all have the same distance in the first picture.
    level: Matrix2<f64>,
    /// How much of the tilt goes into the shape.
    by_tilt: Vector2<f64>,
}

impl View {
    /// `link` is the motion of the link since the reference pose, and `point` its place there.
    fn new(fit: &Fit, camera: usize, link: &Isometry3<f64>, point: &Point3<f64>) -> Option<Self> {
        let (lens, to_camera) = (fit.lenses.get(camera)?, fit.to_camera.get(camera)?);
        let first = to_camera * point;
        let now = to_camera * link * point;
        if first.z <= 0.0 || now.z <= 0.0 {
            return None;
        }
        // One pixel to the side in the first picture is this step on a level surface. On a
        // tilted one, a step along the line of sight comes on top.
        let pixel_by_step = pixel_by_position(lens, &first);
        let across = pixel_by_step.fixed_columns::<2>(0).try_inverse()?;
        let mut step = Matrix3x2::zeros();
        step.fixed_rows_mut::<2>(0).copy_from(&across);
        let turn = to_camera.rotation * link.rotation * to_camera.rotation.inverse();
        let now_by_first = pixel_by_position(lens, &now) * turn.to_rotation_matrix().matrix();
        Some(Self {
            level: now_by_first * step,
            by_tilt: now_by_first * first.coords,
        })
    }

    /// The shape for this tilt.
    fn shape(&self, tilt: &RowVector2<f64>) -> Matrix2<f64> {
        self.level - self.by_tilt * tilt
    }
}

/// The views of one point in all poses.
fn views(fit: &Fit, seen: &Observations, motions: &Motions, track: usize) -> Vec<Option<View>> {
    let link = fit.structure.link_of_track.get(track).copied().flatten();
    let point = fit.points.get(track).copied().flatten();
    let camera = seen.tracks[track].camera;
    let view = |pose: usize| View::new(fit, camera, &motions.link(pose, link?), &point?);
    (0..seen.motors.len()).map(view).collect()
}

/// The tilt that explains the measured shapes best. Without a turn of the part, the shapes do
/// not show it, and it stays near zero.
fn tilt(views: &[Option<View>], measured: &[Option<PatchShape>]) -> RowVector2<f64> {
    let known: Vec<(&View, Matrix2<f64>)> = views
        .iter()
        .zip(measured)
        .filter_map(|(view, shape)| {
            let [a, b, c, d] = (*shape)?;
            Some((view.as_ref()?, Matrix2::new(a, b, c, d)))
        })
        .collect();
    let mut tilt = RowVector2::zeros();
    for _ in 0..ROUNDS {
        let mut pull = RowVector2::zeros();
        let mut hold = (SHAPE_ERROR / USUAL_TILT).powi(2);
        for (view, measured) in &known {
            let miss = (measured - view.shape(&tilt)).norm() / SHAPE_ERROR;
            let weight = 1.0 / (1.0 + miss * miss);
            pull += weight * view.by_tilt.transpose() * (view.level - measured);
            hold += weight * view.by_tilt.norm_squared();
        }
        tilt = pull / hold;
    }
    tilt
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Structure, Track, init::blank_fit};
    use nalgebra::{Unit, Vector3};

    /// One joint that turns about an axis across the line of sight, with one point.
    fn turning(point: Point3<f64>) -> (Fit, Observations) {
        let structure = Structure {
            parent: vec![None],
            link_of_track: vec![Some(0)],
            kinds: vec![mechanism::JointKind::Rotating],
            drives: vec![vec![(0, 1.0)]],
            notes: vec![None],
        };
        let motors: Vec<Vec<f64>> = (-6..=6).map(|step| vec![0.07 * f64::from(step)]).collect();
        let seen = Observations {
            picture_sizes: vec![[1280.0, 720.0]],
            tracks: vec![Track::new(0, vec![None; motors.len() + 1])],
            motors: [vec![vec![0.0]], motors].concat(),
        };
        let mut fit = blank_fit(&seen, &structure, 0.95, false, 0.3);
        fit.screws[0].direction = Unit::new_normalize(Vector3::new(0.2, 1.0, 0.1));
        fit.points = vec![Some(point)];
        (fit, seen)
    }

    /// The shapes of a flat surface with this normal, measured with small steps on it.
    fn true_shapes(
        fit: &Fit,
        seen: &Observations,
        normal: Vector3<f64>,
    ) -> Vec<Option<PatchShape>> {
        let point = fit.points[0].unwrap();
        let one = normal.cross(&Vector3::x()).normalize() * 1e-5;
        let other = normal.cross(&one).normalize() * 1e-5;
        let motions = Motions::new(fit, seen);
        let steps = |pose: usize| {
            let pixel = |step: Vector3<f64>| {
                let place = motions.link(pose, 0) * (point + step);
                fit.lenses[0].project(&place).unwrap()
            };
            let across = |step| pixel(step) - pixel(-step);
            Matrix2::from_columns(&[across(one), across(other)])
        };
        let first = steps(0).try_inverse().unwrap();
        let shape = |pose: usize| {
            let shape = steps(pose) * first;
            Some([shape.m11, shape.m12, shape.m21, shape.m22])
        };
        (0..seen.motors.len()).map(shape).collect()
    }

    fn apart(one: &PatchShape, other: &PatchShape) -> f64 {
        let pairs = one.iter().zip(other);
        pairs.map(|(a, b)| (a - b).abs()).fold(0.0, f64::max)
    }

    #[test]
    fn a_tilted_surface_is_found_in_spite_of_wrong_shapes() {
        let (fit, seen) = turning(Point3::new(0.2, -0.1, 1.1));
        let truth = true_shapes(&fit, &seen, Vector3::new(0.5, 0.3, -1.0));
        let mut measured = truth.clone();
        measured[3] = Some([2.0, -1.0, 0.7, 0.2]);
        measured[5] = None;
        let found = patch_shapes(&fit, &seen, &[measured]).remove(0);
        for (found, truth) in found.iter().zip(&truth) {
            let apart = apart(&found.unwrap(), &truth.unwrap());
            assert!(apart < 0.03, "{apart}");
        }
    }

    #[test]
    fn the_joint_moves_with_its_own_motor() {
        let (mut fit, mut seen) = turning(Point3::new(0.2, -0.1, 1.1));
        let truth = true_shapes(&fit, &seen, Vector3::new(0.5, 0.3, -1.0));
        // Another motor comes first. It moves nothing, so it has no joint.
        for (pose, motors) in seen.motors.iter_mut().enumerate() {
            motors.insert(0, 0.3 * pose as f64);
        }
        fit.structure.drives = vec![vec![(1, 1.0)]];
        fit.structure.notes = vec![None; 2];
        let found = patch_shapes(&fit, &seen, std::slice::from_ref(&truth)).remove(0);
        for (found, truth) in found.iter().zip(&truth) {
            assert!(apart(&found.unwrap(), &truth.unwrap()) < 0.03);
        }
    }

    #[test]
    fn a_track_that_is_new_to_the_fit_has_no_shapes() {
        let (fit, mut seen) = turning(Point3::new(0.2, -0.1, 1.1));
        seen.tracks.push(seen.tracks[0].clone());
        let measured = vec![vec![None; seen.motors.len()]; 2];
        let found = patch_shapes(&fit, &seen, &measured);
        assert!(found[0].iter().all(Option::is_some));
        assert!(found[1].iter().all(Option::is_none));
    }
}
