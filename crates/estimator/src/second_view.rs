//! Joins what two cameras learned of one linkage.
//!
//! What goes in: the parts and their motions as each of two cameras learned them alone. What
//! comes out: one answer with both cameras and the points of both. The cameras share no points,
//! and the axes of a linkage are parallel, so the axes alone do not tell how the two answers
//! lie to each other. The motions do. Each part turns alike in both answers, and one change of
//! size, turn and place in the plane brings all its shifts from one answer to the other. No
//! picture shows how far one answer is shifted along the axes, and nothing depends on it.

use crate::{Fit, Observations, Screw, bodies::Group, wild_points::usual};
use mechanism::Lens;
use nalgebra::{Complex, Isometry3, Matrix2, Matrix3, Rotation3, Translation3, Vector2, Vector3};

/// The parts that one camera shows, in its own frame. The crank comes first.
pub(crate) struct Shown {
    /// The lens of the camera.
    pub lens: Lens,
    /// The axis of the crank.
    pub axis: Screw,
    /// The parts with their motions.
    pub parts: Vec<Group>,
}

/// A change in the plane: `size_and_turn * place + shift`, with places as complex numbers (x is
/// the real part, y the imaginary part). The product with a complex number is a turn and a
/// change of size in one.
#[derive(Clone, Copy, Debug)]
struct Change {
    /// Its length is the size factor, its angle the turn.
    size_and_turn: Complex<f64>,
    /// The shift, after the change of size and the turn.
    shift: Complex<f64>,
}

impl Shown {
    /// Returns the mean place of the points along the axis.
    fn height(&self) -> f64 {
        let along = *self.axis.direction;
        let points = self.parts.iter().flat_map(|part| &part.motion.points);
        let heights: Vec<f64> = points.map(|point| point.coords.dot(&along)).collect();
        heights.iter().sum::<f64>() / heights.len().max(1) as f64
    }
}

/// Returns `fit` with camera `camera` and its points taken from `other`. `fit` has the parts
/// `ours` on its joints `links`. `data` tells which track belongs to which camera. `None` when
/// the motions do not show how the two lie to each other.
pub(crate) fn join_view(
    fit: &Fit,
    links: &[usize],
    ours: &Shown,
    other: &Shown,
    data: &Observations,
    camera: usize,
) -> Option<Fit> {
    // The crank comes first in both. Each other part of `other` belongs to the part of `ours`
    // that turns most like it.
    let same = |index: usize| -> usize {
        let apart = |part: usize| -> f64 {
            let turns = |shown: &Shown, at: usize| shown.parts[at].motion.turns.clone();
            let pairs = turns(ours, part).into_iter().zip(turns(other, index));
            pairs.map(|(a, b)| (a - b).powi(2)).sum()
        };
        let parts = (1..ours.parts.len()).min_by(|&a, &b| apart(a).total_cmp(&apart(b)));
        parts.filter(|_| index > 0).unwrap_or(0)
    };
    let pairs: Vec<usize> = (0..other.parts.len()).map(same).collect();
    let both = pairs.iter().zip(&other.parts);
    let change = change(both.map(|(&same, theirs)| (&ours.parts[same], theirs)))?;
    let (size, place) = place_of(ours, other, change);
    let mut fit = Fit {
        covariance: None,
        ..fit.clone()
    };
    fit.lenses[camera] = other.lens;
    fit.to_camera[camera] = place.inverse();
    for track in (0..fit.points.len()).filter(|&track| data.tracks[track].camera == camera) {
        fit.points[track] = None;
    }
    for (part, &same) in other.parts.iter().zip(&pairs) {
        for (&track, point) in part.tracks.iter().zip(&part.motion.points) {
            fit.structure.link_of_track[track] = Some(links[same]);
            fit.points[track] = Some(place * (point * size));
        }
    }
    Some(fit)
}

/// Puts the points of every camera at the same usual height along the axes, when all axes are
/// parallel. No picture shows how far one camera is shifted along them, so a solution can move
/// a camera far away with all its points. The pictures do not change. With axes that are not
/// parallel, the fit comes back unchanged.
pub(crate) fn level(mut fit: Fit, seen: &Observations) -> Fit {
    /// Largest angle between axes that count as parallel, in radians.
    const PARALLEL: f64 = 0.02;
    let solved = || (0..fit.screws.len()).filter(|&joint| fit.solved[joint]);
    let Some(along) = solved().next().map(|joint| *fit.screws[joint].direction) else {
        return fit;
    };
    let tilted = |joint: usize| fit.screws[joint].direction.cross(&along).norm() > PARALLEL;
    if solved().any(tilted) {
        return fit;
    }
    let own = |fit: &Fit, camera: usize| -> Vec<usize> {
        let tracks = (0..fit.points.len()).filter(|&track| fit.uses(track));
        tracks
            .filter(|&track| seen.tracks[track].camera == camera)
            .collect()
    };
    let height = |fit: &Fit, camera: usize| {
        let points = own(fit, camera)
            .into_iter()
            .filter_map(|track| fit.points[track]);
        usual(points.map(|point| point.coords.dot(&along)).collect())
    };
    let Some(first) = height(&fit, 0) else {
        return fit;
    };
    for camera in 1..fit.lenses.len() {
        let Some(other) = height(&fit, camera) else {
            continue;
        };
        let shift = along * (first - other);
        for track in own(&fit, camera) {
            fit.points[track] = fit.points[track].map(|point| point + shift);
        }
        fit.to_camera[camera] *= Translation3::from(-shift);
    }
    fit
}

/// Returns the change that brings the second part of each pair to the motion of the first, by
/// least squares over all poses. `None` when the motions do not show it. The rule behind the
/// equations: a place that goes from `x` to `turn * x + shift` in every pose must do so after
/// the change too.
fn change<'a>(pairs: impl Iterator<Item = (&'a Group, &'a Group)>) -> Option<Change> {
    let complex = |shift: &Vector2<f64>| Complex::new(shift.x, shift.y);
    let mut square = Matrix2::<Complex<f64>>::zeros();
    let mut pull = Vector2::<Complex<f64>>::zeros();
    for (ours, theirs) in pairs {
        let poses = ours.motion.shifts.iter().zip(&theirs.motion.shifts);
        for ((goal, from), turn) in poses.zip(&theirs.motion.turns) {
            let effect = Vector2::new(
                complex(from),
                Complex::new(1.0, 0.0) - Complex::from_polar(1.0, *turn),
            );
            square += effect.conjugate() * effect.transpose();
            pull += effect.conjugate() * complex(goal);
        }
    }
    let answer = square.try_inverse()? * pull;
    let size = answer[0].norm();
    (size.is_finite() && size > 1e-6).then_some(Change {
        size_and_turn: answer[0],
        shift: answer[1],
    })
}

/// Returns the size factor and the place that take points of the other camera to the frame of
/// the first. The size factor applies first.
fn place_of(ours: &Shown, other: &Shown, change: Change) -> (f64, Isometry3<f64>) {
    let frame = |axis: &Screw| {
        let [a, b] = axis.sideways();
        Rotation3::from_matrix_unchecked(Matrix3::from_columns(&[a, b, *axis.direction]))
    };
    let size = change.size_and_turn.norm();
    let spin = Rotation3::from_axis_angle(&Vector3::z_axis(), change.size_and_turn.arg());
    let to_ours = frame(&ours.axis);
    let turn = to_ours * spin * frame(&other.axis).inverse();
    let shift = Vector3::new(
        change.shift.re,
        change.shift.im,
        ours.height() - size * other.height(),
    );
    let place = Isometry3::from_parts(Translation3::from(to_ours * shift), turn.into());
    (size, place)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::part_motion::PartMotion;
    use nalgebra::{Point3, Rotation2};

    fn part(place: impl Fn(f64) -> (f64, Vector2<f64>)) -> Group {
        let turns = (-6..=6).map(|step| place(0.2 * f64::from(step)));
        let (turns, shifts) = turns.unzip();
        Group {
            tracks: vec![],
            motion: PartMotion {
                turns,
                shifts,
                points: vec![],
                error: 0.0,
            },
        }
    }

    #[test]
    fn the_change_between_two_views_is_found() {
        let (size, spin, shift) = (1.7, 0.6, Vector2::new(0.3, -0.2));
        let course = |turn: f64| (0.4 * turn, Vector2::new(turn, 0.5 * turn * turn));
        // Each place x of the other view is at size * spin * x + shift in ours.
        let changed = |turn: f64| {
            let (own, gone) = course(turn);
            let turned = Rotation2::new(own) * shift;
            (own, Rotation2::new(spin) * gone * size + shift - turned)
        };
        let (ours, theirs) = (part(changed), part(course));
        let found = change([(&ours, &theirs)].into_iter()).unwrap();
        assert!((found.size_and_turn - Complex::from_polar(size, spin)).norm() < 1e-9);
        assert!((found.shift - Complex::new(shift.x, shift.y)).norm() < 1e-9);
    }

    #[test]
    fn a_camera_that_went_along_the_axes_comes_back() {
        use crate::{Structure, Track, init::blank_fit};
        let structure = Structure {
            parent: vec![None],
            link_of_track: vec![Some(0); 2],
            kinds: vec![mechanism::JointKind::Rotating],
            drives: vec![vec![(0, 1.0)]],
            notes: vec![None],
        };
        let seen = Observations {
            picture_sizes: vec![[1280.0, 720.0]; 2],
            motors: vec![vec![0.0]],
            tracks: [0, 1].map(|camera| Track::new(camera, vec![None])).to_vec(),
        };
        let mut fit = blank_fit(&seen, &structure, 0.95, false, 0.3);
        let along = *fit.screws[0].direction;
        let far = Point3::new(0.1, 0.0, 1.0) + along * 40.0;
        fit.points = vec![Some(Point3::new(0.0, 0.0, 1.0)), Some(far)];
        let before = fit.to_camera[1] * far;
        let fit = level(fit, &seen);
        let point = fit.points[1].unwrap();
        assert!((point - Point3::new(0.1, 0.0, 1.0)).norm() < 1e-9);
        // The camera sees the point where it saw it before.
        assert!((fit.to_camera[1] * point - before).norm() < 1e-9);
    }
}
