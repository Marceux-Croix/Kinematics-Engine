//! Small tools to paint the patterns: smooth random values and changes of a color.

use crate::cell_noise::cell_value;

/// Red, green and blue, each from 0 to 1.
pub type Color = [f32; 3];

/// A repeatable value from 0 to 1 that changes smoothly over distances of `size`. Each
/// `layer` gives different values.
pub fn smooth([x, y]: [f64; 2], size: [f64; 2], layer: i64) -> f64 {
    let (x, y) = (x / size[0], y / size[1]);
    let corner =
        |dx: i64, dy: i64| cell_value([x.floor() as i64 + dx, y.floor() as i64 + dy, layer]);
    let [u, v] = [x, y].map(|at| {
        let part = at.rem_euclid(1.0);
        part * part * (3.0 - 2.0 * part)
    });
    let low = corner(0, 0) * (1.0 - u) + corner(1, 0) * u;
    let high = corner(0, 1) * (1.0 - u) + corner(1, 1) * u;
    low * (1.0 - v) + high * v
}

/// Makes a color lighter or darker.
pub fn lit(color: Color, light: f64) -> Color {
    color.map(|channel| (channel * light as f32).clamp(0.0, 1.0))
}

/// Gives a color a fine grain: its light changes by up to `strength` over `size`.
pub fn grain(color: Color, place: [f64; 2], size: f64, strength: f64) -> Color {
    let value = smooth(place, [size, size], 90);
    lit(color, 1.0 + 2.0 * strength * (value - 0.5))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_smooth_value_changes_little_over_a_small_step() {
        let value = |x| smooth([x, 0.3], [0.1, 0.1], 1);
        for step in 0..100 {
            let at = f64::from(step) * 0.013;
            assert!((value(at) - value(at + 0.001)).abs() < 0.02);
            assert!((0.0..=1.0).contains(&value(at)));
        }
        assert_ne!(value(0.0), value(0.5));
    }

    #[test]
    fn light_stays_between_zero_and_one() {
        assert_eq!(lit([0.5, 0.9, 0.0], 2.0), [1.0, 1.0, 0.0]);
    }
}
