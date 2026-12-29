//! A film on the wall behind the machine: soft shapes that drift and change all the time.

use crate::cell_noise::cell_value;

/// Size of the shapes, in radians and in lengths of the arm.
const SIZE: [f64; 2] = [0.16, 0.24];
/// How many sizes the shapes drift in a second, sideways and upward.
const DRIFT: [f64; 2] = [0.5, 0.2];
/// The shapes change their colors this often, in seconds.
const CHANGE: f64 = 5.0;

/// The color at an angle about the arm and a height, at a time in seconds.
pub fn film([angle, height]: [f64; 2], time: f64) -> [f32; 3] {
    let x = angle / SIZE[0] + DRIFT[0] * time;
    let y = height / SIZE[1] + DRIFT[1] * time;
    let (picture, fade) = ((time / CHANGE).floor() as i64, (time / CHANGE).fract());
    let corner = |dx: i64, dy: i64, channel: i64| {
        let place = [x.floor() as i64 + dx, y.floor() as i64 + dy];
        let at = |picture| cell_value([place[0], place[1] + 1000 * channel, picture]);
        at(picture) * (1.0 - fade) + at(picture + 1) * fade
    };
    let (u, v) = (x.rem_euclid(1.0), y.rem_euclid(1.0));
    [0, 1, 2].map(|channel| {
        let low = corner(0, 0, channel) * (1.0 - u) + corner(1, 0, channel) * u;
        let high = corner(0, 1, channel) * (1.0 - u) + corner(1, 1, channel) * u;
        (0.1 + 0.8 * (low * (1.0 - v) + high * v)) as f32
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_film_never_stands_still_and_has_no_jumps() {
        let at = |time| f64::from(film([0.3, 0.5], time)[0]);
        assert!((at(1.0) - at(3.0)).abs() > 0.01);
        assert!((at(4.999) - at(5.001)).abs() < 0.01);
    }
}
