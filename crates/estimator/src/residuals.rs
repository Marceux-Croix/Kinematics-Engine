//! Compares the seen pixels with those that a fit predicts, and tells how each prediction
//! changes with each unknown.
//!
//! What goes in: a `Fit` and the observations. What comes out: for each track and pose the
//! error in pixels, and on request its derivatives. To predict a pixel, the point is moved by
//! all joints between the base and its link, taken to the frame of its camera, and projected
//! through the lens. The solver needs the derivatives to find a better step.

use crate::{
    Fit, Observations,
    loops::{Closed, close},
    model::CAMERA_SIZE,
};
use nalgebra::{Isometry3, Matrix2x3, Point2, Point3, Vector2, Vector3};

/// How a pixel changes with the shared unknowns: the index of each unknown with its effect.
pub(crate) type Slopes = Vec<(usize, Vector2<f64>)>;

/// The error of one seen pixel, with its derivatives at the present fit.
pub(crate) struct Row {
    /// Predicted minus seen pixel, divided by the blur.
    pub error: Vector2<f64>,
    /// How the pixel changes with the shared unknowns. Unknowns without an effect are left out.
    pub shared: Slopes,
    /// How the pixel changes with the place of the point (x, y, z).
    pub point: Matrix2x3<f64>,
}

/// How every link moves in every pose, calculated once for a fit and then used for all points.
pub(crate) struct Motions {
    /// `[pose][joint]`: the motion of the joint alone.
    joints: Vec<Vec<Isometry3<f64>>>,
    /// `[pose][joint]`: the motion of all joints between the base and this one.
    before: Vec<Vec<Isometry3<f64>>>,
    /// For each joint, the joints from the base to it, itself included.
    chains: Vec<Vec<usize>>,
    /// The state of the closed rings in each pose. Empty when the machine has none.
    pub loops: Vec<Closed>,
}

impl Motions {
    /// Calculates the motions of all links in all poses.
    pub fn new(fit: &Fit, seen: &Observations) -> Self {
        Self::build(fit, seen, false)
    }

    /// The same, and also how the passive joints change with the unknowns. The solver needs
    /// this.
    pub fn with_slopes(fit: &Fit, seen: &Observations) -> Self {
        Self::build(fit, seen, true)
    }

    /// Does the work of `new` and `with_slopes`. The position of a joint is its gear ratio
    /// times the movement of its motor. Where there are pins, the closed rings give the
    /// positions.
    fn build(fit: &Fit, seen: &Observations, with_slopes: bool) -> Self {
        let motors = fit.screws.len();
        let chains: Vec<_> = (0..motors).map(|m| fit.structure.chain(m)).collect();
        let driven = |pose: usize| -> Vec<f64> {
            let turn = |m: usize| fit.ratios[m] * seen.moved(pose, m);
            (0..motors).map(turn).collect()
        };
        let loops: Vec<Closed> = match fit.pins.is_empty() {
            true => vec![],
            false => (0..seen.motors.len())
                .map(|pose| close(fit, &driven(pose), with_slopes))
                .collect(),
        };
        let joints: Vec<Vec<_>> = (0..seen.motors.len())
            .map(|pose| {
                let positions = match loops.get(pose) {
                    Some(closed) => closed.positions.clone(),
                    None => driven(pose),
                };
                let screws = fit.screws.iter().zip(positions);
                screws.map(|(screw, at)| screw.motion(at)).collect()
            })
            .collect();
        let before = joints
            .iter()
            .map(|joint| {
                let carried = |chain: &Vec<usize>| {
                    chain[..chain.len() - 1]
                        .iter()
                        .fold(Isometry3::identity(), |total, &m| total * joint[m])
                };
                chains.iter().map(carried).collect()
            })
            .collect();
        Self {
            joints,
            before,
            chains,
            loops,
        }
    }

    /// Returns the motion of the link that joint `motor` carries, from the reference pose to
    /// `pose`.
    pub fn link(&self, pose: usize, motor: usize) -> Isometry3<f64> {
        self.before[pose][motor] * self.joints[pose][motor]
    }
}

/// Returns predicted minus seen pixel, or `None` when the point was not seen in this pose, has
/// no place, or is behind the camera. The error of a pixel that is less exact counts less: it
/// is divided by its blur.
pub(crate) fn error(
    fit: &Fit,
    seen: &Observations,
    motions: &Motions,
    track: usize,
    pose: usize,
) -> Option<Vector2<f64>> {
    let pixel = seen.tracks[track].pixels[pose]?;
    let predicted = predicted(fit, seen, motions, track, pose)?;
    let miss = Vector2::new(predicted.x - pixel[0], predicted.y - pixel[1]);
    Some(miss / seen.tracks[track].blur_at(pose))
}

/// Returns the pixel where the fit puts a point in a pose. `None` when the point has no link or
/// no place, or is behind the camera.
pub(crate) fn predicted(
    fit: &Fit,
    seen: &Observations,
    motions: &Motions,
    track: usize,
    pose: usize,
) -> Option<Point2<f64>> {
    let link = fit.structure.link_of_track[track]?;
    predicted_on(fit, seen, motions, track, pose, link)
}

/// Returns the pixel for the case that the point is on `link`, whatever link the fit has for
/// it.
pub(crate) fn predicted_on(
    fit: &Fit,
    seen: &Observations,
    motions: &Motions,
    track: usize,
    pose: usize,
    link: usize,
) -> Option<Point2<f64>> {
    let point = fit.points[track]?;
    let camera = seen.tracks[track].camera;
    let in_camera = fit.to_camera[camera] * (motions.link(pose, link) * point);
    fit.lenses[camera].project(&in_camera)
}

/// Returns the error of one pixel with its derivatives. `None` in the same cases as `error`.
/// The first camera has no unknown place, because its frame is the frame of the whole fit. The
/// row takes the memory of `room` for its slopes, so that a caller can use it again for the next
/// pixel. The numbers in it do not matter.
pub(crate) fn row(
    fit: &Fit,
    seen: &Observations,
    motions: &Motions,
    track: usize,
    pose: usize,
    room: &mut Slopes,
) -> Option<Row> {
    let error = error(fit, seen, motions, track, pose)?;
    let (motor, point) = (fit.structure.link_of_track[track]?, fit.points[track]?);
    let camera = seen.tracks[track].camera;
    let link = motions.link(pose, motor);
    let moved = link * point;
    let place = fit.to_camera[camera];
    let sharp = 1.0 / seen.tracks[track].blur_at(pose);
    let in_camera = place * moved;
    let lens = &fit.lenses[camera];
    let by_position = pixel_by_position(lens, &in_camera);

    let column = camera * CAMERA_SIZE;
    let (x, y) = (in_camera.x / in_camera.z, in_camera.y / in_camera.z);
    let squared = x * x + y * y;
    let flat = Vector2::new(x, y) * lens.focal;
    let stretch = 1.0 + squared * (lens.radial[0] + squared * lens.radial[1]);
    let mut shared = std::mem::take(room);
    shared.clear();
    shared.extend([
        (column, flat * stretch),
        (column + 1, flat * squared),
        (column + 2, flat * squared * squared),
    ]);
    if camera > 0 {
        for axis in 0..3 {
            let mut unit = Vector3::zeros();
            unit[axis] = 1.0;
            shared.push((
                column + 3 + axis,
                by_position * unit.cross(&in_camera.coords),
            ));
            shared.push((column + 6 + axis, by_position * unit));
        }
    }

    let to_pixel = by_position * place.rotation.to_rotation_matrix().matrix();
    for &joint in &motions.chains[motor] {
        let before = motions.before[pose][joint];
        // The point after the movement of this joint, but without the movements of the joints
        // before it.
        let far = before.inverse() * moved;
        let screw = &fit.screws[joint];
        let start = fit.screw_start(joint);
        let closed = motions.loops.get(pose);
        let position = closed.map_or_else(
            || fit.ratios[joint] * seen.moved(pose, joint),
            |closed| closed.positions[joint],
        );
        for (index, by_axis) in screw
            .by_axis(&motions.joints[pose][joint], &far)
            .iter()
            .enumerate()
        {
            shared.push((start + index, to_pixel * (before.rotation * by_axis)));
        }
        let sweep = to_pixel * (before.rotation * screw.velocity(&far));
        if fit.is_passive(joint) {
            let slopes = closed.map_or(&[][..], |closed| &closed.slopes[joint]);
            shared.extend(
                slopes
                    .iter()
                    .map(|(column, slope)| (*column, sweep * *slope)),
            );
        } else {
            shared.push((start + 4, sweep * position));
        }
    }
    for (_, effect) in &mut shared {
        *effect *= sharp;
    }
    Some(Row {
        error,
        shared,
        point: to_pixel * link.rotation.to_rotation_matrix().matrix() * sharp,
    })
}

/// Returns how the pixel of a point changes with its place in the camera frame: two rows (pixel
/// x, y) and three columns (place x, y, z). The point must be in front of the camera.
pub(crate) fn pixel_by_position(lens: &mechanism::Lens, point: &Point3<f64>) -> Matrix2x3<f64> {
    let (x, y, inverse) = (point.x / point.z, point.y / point.z, 1.0 / point.z);
    let squared = x * x + y * y;
    let [k1, k2] = lens.radial;
    let stretch = 1.0 + squared * (k1 + squared * k2);
    let slope = 2.0 * (k1 + 2.0 * squared * k2);
    // First how the distorted place changes with the ideal one (without distortion), then how
    // that changes with the point.
    let (xx, xy, yy) = (
        stretch + slope * x * x,
        slope * x * y,
        stretch + slope * y * y,
    );
    Matrix2x3::new(xx, xy, -(xx * x + xy * y), xy, yy, -(xy * x + yy * y)) * (lens.focal * inverse)
}
