//! The patterns of the scenes that are kept for the final exam of the scene trial. No part
//! of the program was tuned on them.
//!
//! Places on the table are in lengths of the arm. On the wall, the first value is the angle
//! about the arm in radians and the second is the height in lengths of the arm.

use crate::cell_noise::cell_value;

/// Red, green and blue, each from 0 to 1.
type Color = [f32; 3];

/// Bricks with light joints between them: a pattern that repeats everywhere.
pub fn brick_wall([angle, height]: [f64; 2]) -> Color {
    const SIZE: [f64; 2] = [0.14, 0.09];
    let row = (height / SIZE[1]).floor();
    let along = angle / SIZE[0] + 0.5 * row.rem_euclid(2.0);
    let edge = along.rem_euclid(1.0) < 0.06 || (height / SIZE[1]).rem_euclid(1.0) < 0.1;
    let light = 0.8 + 0.3 * cell_value([along.floor() as i64, row as i64, 11]) as f32;
    if edge {
        [0.72, 0.70, 0.66]
    } else {
        [0.52, 0.27, 0.20].map(|channel| channel * light)
    }
}

/// Square tiles in two colors, like a kitchen floor.
pub fn tiles([x, y]: [f64; 2]) -> Color {
    const SIZE: f64 = 0.22;
    let (column, row) = ((x / SIZE).floor(), (y / SIZE).floor());
    if (column + row).rem_euclid(2.0) < 1.0 {
        [0.82, 0.81, 0.77]
    } else {
        [0.30, 0.36, 0.40]
    }
}

/// A cloth with colored stripes in both directions.
pub fn checked_cloth([x, y]: [f64; 2]) -> Color {
    let stripe = |value: f64| (value / 0.12).rem_euclid(1.0) < 0.45;
    match (stripe(x), stripe(y)) {
        (true, true) => [0.22, 0.34, 0.50],
        (false, false) => [0.86, 0.86, 0.82],
        _ => [0.54, 0.60, 0.67],
    }
}

/// Screens all along the wall. The picture on each one changes every two seconds.
pub fn screens([angle, height]: [f64; 2], wall: Color, time: f64) -> Color {
    let across = (angle / 0.7).rem_euclid(1.0);
    let up = (height - 0.35) / 0.6;
    if !(0.15..0.85).contains(&across) || !(0.0..1.0).contains(&up) {
        return wall;
    }
    let part = [(across * 9.0).floor() as i64, (up * 5.0).floor() as i64];
    let picture = (time / 2.0).floor() as i64;
    let screen = (angle / 0.7).floor() as i64;
    [0, 1, 2].map(|channel| {
        0.1 + 0.8 * cell_value([part[0] + 20 * screen, part[1] + 20 * channel, picture]) as f32
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn neighbor_tiles_have_different_colors() {
        assert_ne!(tiles([0.1, 0.1]), tiles([0.3, 0.1]));
        assert_eq!(tiles([0.1, 0.1]), tiles([0.3, 0.3]));
    }

    #[test]
    fn a_brick_row_is_moved_by_half_a_brick() {
        let joint = |height| brick_wall([0.001, height]) == [0.72, 0.70, 0.66];
        assert!(joint(0.05));
        assert!(!joint(0.14));
    }

    #[test]
    fn a_screen_changes_and_the_wall_beside_it_does_not() {
        let wall = [0.5; 3];
        let changes = |place| screens(place, wall, 0.0) != screens(place, wall, 5.0);
        assert!(changes([0.35, 0.6]));
        assert!(!changes([0.01, 0.6]));
    }

    #[test]
    fn a_cloth_has_three_colors() {
        assert_ne!(checked_cloth([0.01, 0.01]), checked_cloth([0.10, 0.10]));
        assert_ne!(checked_cloth([0.01, 0.10]), checked_cloth([0.10, 0.10]));
    }
}
