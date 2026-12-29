//! The difference between seen and predicted pixels, and how it changes with
//! each unknown.

use crate::{
    Fit, Observations,
    loops::{Closed, close},
    model::CAMERA_SIZE,
};
use nalgebra::{Isometry3, Matrix2x3, Point2, Point3, Vector2, Vector3};

/// One seen pixel, linearized about the present fit.
pub(crate) struct Row {
    pub error: Vector2<f64>,
    /// Column of the shared unknowns, with its effect on the pixel.
    pub shared: Vec<(usize, Vector2<f64>)>,
    pub point: Matrix2x3<f64>,
}

pub(crate) struct Motions {
    /// `[pose][motor]`: motion of the joint alone.
    joints: Vec<Vec<Isometry3<f64>>>,
    /// `[pose][motor]`: motion of everything between the base and the joint.
    before: Vec<Vec<Isometry3<f64>>>,
    chains: Vec<Vec<usize>>,
    /// One for each pose, when the machine has loops.
    pub loops: Vec<Closed>,
}

impl Motions {
    pub fn new(fit: &Fit, seen: &Observations) -> Self {
        Self::build(fit, seen, false)
    }

    /// Also tells how the passive joints change with the unknowns.
    pub fn with_slopes(fit: &Fit, seen: &Observations) -> Self {
        Self::build(fit, seen, true)
    }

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

    pub fn link(&self, pose: usize, motor: usize) -> Isometry3<f64> {
        self.before[pose][motor] * self.joints[pose][motor]
    }
}

/// Distance in pixels between seen and predicted, or `None` when the point is
/// not part of the fit or falls behind the camera. A place that is less exact counts less:
/// its distance is divided by its blur.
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

/// The pixel where the fit puts a point in a pose.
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

/// The same for a point that is taken to be on `link`.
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

pub(crate) fn row(
    fit: &Fit,
    seen: &Observations,
    motions: &Motions,
    track: usize,
    pose: usize,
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
    let mut shared = vec![
        (column, flat * stretch),
        (column + 1, flat * squared),
        (column + 2, flat * squared * squared),
    ];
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
        // The point as the joint sees it, after its movement.
        let far = before.inverse() * moved;
        let screw = &fit.screws[joint];
        let start = fit.screw_start(joint);
        let closed = motions.loops.get(pose);
        let position = closed.map_or_else(
            || fit.ratios[joint] * seen.moved(pose, joint),
            |closed| closed.positions[joint],
        );
        for (index, by_axis) in screw.by_axis(position, &far).iter().enumerate() {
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

pub(crate) fn pixel_by_position(lens: &mechanism::Lens, point: &Point3<f64>) -> Matrix2x3<f64> {
    let (x, y, inverse) = (point.x / point.z, point.y / point.z, 1.0 / point.z);
    let squared = x * x + y * y;
    let [k1, k2] = lens.radial;
    let stretch = 1.0 + squared * (k1 + squared * k2);
    let slope = 2.0 * (k1 + 2.0 * squared * k2);
    // Change of the distorted place with the ideal place, then with the point.
    let (xx, xy, yy) = (
        stretch + slope * x * x,
        slope * x * y,
        stretch + slope * y * y,
    );
    Matrix2x3::new(xx, xy, -(xx * x + xy * y), xy, yy, -(xy * x + yy * y)) * (lens.focal * inverse)
}
