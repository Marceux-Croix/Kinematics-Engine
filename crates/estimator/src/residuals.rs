//! The difference between seen and predicted pixels, and how it changes with
//! each unknown.

use crate::{Fit, Observations, model::CAMERA_SIZE};
use nalgebra::{Isometry3, Matrix2x3, Point2, Point3, Vector2, Vector3};

/// One seen pixel, linearized about the present fit.
pub(crate) struct Row {
    pub track: usize,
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
}

impl Motions {
    pub fn new(fit: &Fit, seen: &Observations) -> Self {
        let motors = fit.screws.len();
        let chains: Vec<_> = (0..motors).map(|m| fit.structure.chain(m)).collect();
        let joints: Vec<Vec<_>> = (0..seen.motors.len())
            .map(|pose| {
                let turn = |m: usize| fit.screws[m].motion(fit.ratios[m] * seen.moved(pose, m));
                (0..motors).map(turn).collect()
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
        }
    }

    fn link(&self, pose: usize, motor: usize) -> Isometry3<f64> {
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
    let (motor, point) = (fit.structure.link_of_track[track]?, fit.points[track]?);
    let camera = seen.tracks[track].camera;
    let in_camera = fit.to_camera[camera] * (motions.link(pose, motor) * point);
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
        let turn = motions.joints[pose][joint];
        // The point as the joint sees it: `near` before its turn, `far` after.
        let far = before.inverse() * moved;
        let near = turn.inverse() * far;
        let screw = &fit.screws[joint];
        let sideways = screw.sideways();
        for (index, side) in sideways.iter().enumerate() {
            let tilt = side.cross(&(far - screw.through))
                - turn.rotation * side.cross(&(near - screw.through));
            let shift = side - turn.rotation * side;
            let start = fit.screw_start(joint) + index;
            shared.push((start, to_pixel * (before.rotation * tilt)));
            let start = start + 2;
            shared.push((start, to_pixel * (before.rotation * shift)));
        }
        let turned = fit.ratios[joint] * seen.moved(pose, joint);
        let sweep = screw.velocity(&far) * turned;
        shared.push((
            fit.screw_start(joint) + 4,
            to_pixel * (before.rotation * sweep),
        ));
    }
    for (_, effect) in &mut shared {
        *effect *= sharp;
    }
    Some(Row {
        track,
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
