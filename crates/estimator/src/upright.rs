//! Finds which way is up, for any machine.
//!
//! The model of the machine should stand upright on the screen, but nothing measures the
//! vertical. A webcam usually stands upright, so the vertical is at right angles to the
//! left-right direction of its picture and points to the top of it.

use nalgebra::{Rotation3, Unit, Vector3};

/// Largest cosine of the angle between a vertical and the left-right direction of a picture.
/// The angle may differ from a right angle by 15 degrees. The same angle is the limit between
/// an axis and the vertical that two cameras show.
const SQUARE: f64 = 0.26;
/// Cosine: with one camera, a vertical is within 60 degrees of the top of the picture.
const TOWARD_TOP: f64 = 0.5;
/// Sine of the angle between two cameras that is enough to compare them (17 degrees).
const APART: f64 = 0.3;

/// Returns the direction up, in the frame of the first camera. `cameras` holds the turn from
/// that frame to the frame of each camera. `axis` is the axis of the joint at the base. When it
/// agrees with the cameras, the axis itself is the answer, because many machines have an
/// exactly vertical one. Without such an axis, two cameras that look from different sides show
/// the vertical well, but one camera shows it only as well as it is level.
pub(crate) fn upward(cameras: &[Rotation3<f64>], axis: Unit<Vector3<f64>>) -> Unit<Vector3<f64>> {
    let own = |direction: Vector3<f64>| cameras.iter().map(move |turn| turn.inverse() * direction);
    let sides: Vec<Vector3<f64>> = own(Vector3::x()).collect();
    let tops: Vector3<f64> = own(-Vector3::y()).sum();
    let top = Unit::try_new(tops, 1e-6).unwrap_or(-Vector3::y_axis());
    let turned_up = |direction: Unit<Vector3<f64>>| {
        if direction.dot(&top) < 0.0 {
            -direction
        } else {
            direction
        }
    };
    let pairs = sides
        .iter()
        .enumerate()
        .flat_map(|(index, a)| sides[index + 1..].iter().map(move |b| a.cross(b)));
    let widest = pairs.max_by(|a, b| a.norm().total_cmp(&b.norm()));
    let agreed = widest
        .filter(|cross| cross.norm() > APART)
        .map(|cross| turned_up(Unit::new_normalize(cross)));

    let axis = turned_up(axis);
    let fits = match agreed {
        Some(up) => axis.dot(&up) > (1.0 - SQUARE * SQUARE).sqrt(),
        None => axis.dot(&top) > TOWARD_TOP && sides.iter().all(|s| s.dot(&axis).abs() < SQUARE),
    };
    if fits { axis } else { agreed.unwrap_or(top) }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Turns the frame of the room (z up) to that of an upright camera, which looks from
    /// a direction and down by an angle, both in degrees.
    fn camera(direction: f64, down: f64) -> Rotation3<f64> {
        let (direction, down) = (direction.to_radians(), down.to_radians());
        let level = Vector3::new(direction.cos(), direction.sin(), 0.0);
        let forward = -level * down.cos() - Vector3::z() * down.sin();
        let right = forward.cross(&Vector3::z()).normalize();
        Rotation3::from_basis_unchecked(&[right, forward.cross(&right), forward]).inverse()
    }

    /// Angle in degrees between the answer and the true vertical.
    fn error(places: &[[f64; 2]], axis_in_room: Vector3<f64>) -> f64 {
        let cameras: Vec<_> = places.iter().map(|[a, b]| camera(*a, *b)).collect();
        let first = cameras[0];
        let from_first: Vec<_> = cameras.iter().map(|c| c * first.inverse()).collect();
        let up = upward(&from_first, Unit::new_normalize(first * axis_in_room));
        up.angle(&(first * Vector3::z())).to_degrees()
    }

    #[test]
    fn the_sign_of_the_first_axis_does_not_matter() {
        for down in [5.0, 25.0, 50.0] {
            for axis in [Vector3::z(), -Vector3::z()] {
                assert!(error(&[[20.0, down]], axis) < 1e-6);
                assert!(error(&[[20.0, down], [80.0, down]], axis) < 1e-6);
            }
        }
    }

    #[test]
    fn two_cameras_know_the_vertical_of_a_machine_without_a_vertical_axis() {
        for axis in [Vector3::x(), Vector3::y(), Vector3::new(1.0, 1.0, 1.0)] {
            assert!(error(&[[20.0, 25.0], [80.0, 40.0]], axis) < 1e-6);
        }
    }

    #[test]
    fn one_camera_is_off_by_no_more_than_it_looks_down() {
        assert!(error(&[[20.0, 25.0]], Vector3::x()) < 25.1);
        assert!(error(&[[90.0, 25.0]], Vector3::x()) < 25.1);
    }
}
