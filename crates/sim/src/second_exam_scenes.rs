//! The patterns of the scenes that are kept for the second final exam of the scene trial. No
//! part of the program was tuned on them.
//!
//! Places on the table are in lengths of the arm. On the wall, the first value is the angle
//! about the arm in radians and the second is the height in lengths of the arm.

use crate::cell_noise::cell_value;

/// Red, green and blue, each from 0 to 1.
type Color = [f32; 3];

/// A curtain with folds that sway a little in the draft.
pub fn curtain([angle, height]: [f64; 2], time: f64) -> Color {
    let sway = 0.012 * (1.1 * time + 2.0 * height).sin() * (1.5 - height).max(0.0);
    let fold = (72.0 * (angle + sway) + 1.5 * (5.0 * angle).sin()).sin();
    let light = 0.78 + 0.22 * fold as f32;
    [0.68, 0.60, 0.46].map(|channel| channel * light)
}

/// A carpet with fine speckles of many colors.
pub fn carpet([x, y]: [f64; 2]) -> Color {
    const SPECKLE: f64 = 0.018;
    let cell = [(x / SPECKLE).floor() as i64, (y / SPECKLE).floor() as i64];
    let light = 0.55 + 0.5 * cell_value([cell[0], cell[1], 21]) as f32;
    let tint = cell_value([cell[0], cell[1], 22]) as f32;
    [0.46 + 0.16 * tint, 0.42, 0.52 - 0.16 * tint].map(|channel| channel * light)
}

/// Posters side by side: each has its own paper and rows of dark print.
pub fn posters([angle, height]: [f64; 2], wall: Color) -> Color {
    let across = (angle / 0.42).rem_euclid(1.0);
    let up = (height - 0.25) / 0.85;
    if !(0.08..0.92).contains(&across) || !(0.0..1.0).contains(&up) {
        return wall;
    }
    let poster = (angle / 0.42).floor() as i64;
    let paper = [0, 1, 2].map(|c| 0.55 + 0.4 * cell_value([poster, c, 23]) as f32);
    let (row, letter) = ((up * 14.0).floor(), (across * 24.0).floor());
    let is_line = (up * 14.0).rem_euclid(1.0) < 0.55;
    if is_line && cell_value([letter as i64 + 40 * poster, row as i64, 24]) < 0.6 {
        [0.12, 0.12, 0.15]
    } else {
        paper
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_curtain_sways_and_the_others_have_a_pattern() {
        assert_ne!(curtain([0.3, 0.5], 0.0), curtain([0.3, 0.5], 1.5));
        assert_ne!(carpet([0.1, 0.1]), carpet([0.13, 0.1]));
        let wall = [0.5; 3];
        assert_eq!(posters([0.01, 0.5], wall), wall);
        assert_ne!(posters([0.2, 0.5], wall), wall);
    }
}
