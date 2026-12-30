//! The patterns of the scenes of the third final test of the scene trial. No part of the
//! program was tuned on them.
//!
//! Places on the table are in lengths of the arm. On the wall, the first value is the angle
//! about the arm in radians and the second is the height in lengths of the arm.

use crate::cell_noise::cell_value;

/// Red, green and blue, each from 0 to 1.
type Color = [f32; 3];

/// A green mat for cutting, with thin lines and stronger lines.
pub fn cutting_mat([x, y]: [f64; 2]) -> Color {
    let is_near_line = |apart: f64, half: f64| {
        [x, y].iter().any(|at| {
            let away = (at / apart).rem_euclid(1.0);
            away.min(1.0 - away) * apart < half
        })
    };
    if is_near_line(0.25, 0.004) {
        [0.86, 0.88, 0.70]
    } else if is_near_line(0.05, 0.0015) {
        [0.45, 0.66, 0.52]
    } else {
        [0.13, 0.40, 0.33]
    }
}

/// A board with rows of holes, on which dark tools hang.
pub fn tool_board([angle, height]: [f64; 2]) -> Color {
    const HOLES: f64 = 0.07;
    const TOOLS: f64 = 0.24;
    let tool = (angle / TOOLS).floor() as i64;
    let across = (angle / TOOLS).rem_euclid(1.0) - 0.5;
    let up = height - 0.35 - 0.3 * cell_value([tool, 0, 31]);
    let handle = across.abs() < 0.09 && (0.0..0.35).contains(&up);
    let head = across.abs() < 0.12 + 0.2 * cell_value([tool, 1, 31]) && (0.35..0.45).contains(&up);
    if handle {
        return match cell_value([tool, 2, 31]) < 0.5 {
            true => [0.72, 0.16, 0.12],
            false => [0.16, 0.16, 0.18],
        };
    }
    if head {
        return [0.42, 0.43, 0.45];
    }
    let from_hole = [angle, height].map(|at| (at / HOLES).rem_euclid(1.0) - 0.5);
    match from_hole[0].hypot(from_hole[1]) < 0.16 {
        true => [0.20, 0.15, 0.10],
        false => [0.70, 0.56, 0.38],
    }
}

/// Polished stone with grains of three colors in several sizes.
pub fn granite([x, y]: [f64; 2]) -> Color {
    const GRAINS: [Color; 3] = [[0.30, 0.29, 0.30], [0.62, 0.58, 0.56], [0.74, 0.66, 0.60]];
    let grain = |size: f64, layer: i64| {
        let shifted = x + 0.4 * size * (y / size * 1.7).sin();
        cell_value([
            (shifted / size).floor() as i64,
            (y / size).floor() as i64,
            layer,
        ])
    };
    let mixed = 0.6 * grain(0.045, 32) + 0.4 * grain(0.014, 33);
    GRAINS[((mixed * 3.0) as usize).min(2)]
}

/// Windows with leaves outside that move in the wind, between pieces of `wall`.
pub fn windows([angle, height]: [f64; 2], wall: Color, time: f64) -> Color {
    let across = (angle / 0.8).rem_euclid(1.0);
    let up = (height - 0.3) / 1.2;
    if !(0.15..0.85).contains(&across) || !(0.0..1.0).contains(&up) {
        return wall;
    }
    let is_frame = (across - 0.5).abs() < 0.02 || (up - 0.5).abs() < 0.015;
    if is_frame {
        return [0.88, 0.88, 0.86];
    }
    let wind = 0.02 * (0.9 * time + 3.0 * angle).sin() + 0.008 * (2.7 * time + 9.0 * height).sin();
    let leaf = [((angle + wind) / 0.05).floor(), (height / 0.05).floor()].map(|at| at as i64);
    let light = cell_value([leaf[0], leaf[1], 34]) as f32;
    match cell_value([leaf[0], leaf[1], 35]) < 0.6 {
        true => [0.24, 0.42, 0.18].map(|channel| channel * (0.6 + 0.8 * light)),
        false => [0.78, 0.86, 0.93],
    }
}

/// A cloth with stripes of different widths.
pub fn striped_cloth([x, y]: [f64; 2]) -> Color {
    let along = 0.8 * x + 0.6 * y;
    match (along / 0.09).rem_euclid(1.0) {
        part if part < 0.45 => [0.88, 0.86, 0.80],
        part if part < 0.55 => [0.70, 0.24, 0.22],
        part if part < 0.90 => [0.34, 0.44, 0.60],
        _ => [0.70, 0.24, 0.22],
    }
}

/// Wallpaper with one flower again and again, so that every place looks like many others.
pub fn wallpaper([angle, height]: [f64; 2]) -> Color {
    const APART: f64 = 0.16;
    let row = (height / APART).floor();
    let shifted = angle / APART + 0.5 * row.rem_euclid(2.0);
    let x = shifted.rem_euclid(1.0) - 0.5;
    let y = (height / APART).rem_euclid(1.0) - 0.5;
    let (away, turn) = (x.hypot(y), y.atan2(x));
    if away < 0.09 {
        [0.86, 0.70, 0.24]
    } else if away < 0.22 + 0.12 * (5.0 * turn).cos() {
        [0.62, 0.32, 0.42]
    } else {
        [0.84, 0.82, 0.74]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// How many colors a pattern shows along a slanted line.
    fn colors(pattern: impl Fn([f64; 2]) -> Color) -> usize {
        let places = (0..400).map(|step| f64::from(step) * 0.003);
        let mut seen: Vec<Color> = places.map(|at| pattern([at, 0.3 + 0.7 * at])).collect();
        seen.sort_by(|a, b| a.partial_cmp(b).expect("colors are numbers"));
        seen.dedup();
        seen.len()
    }

    #[test]
    fn every_pattern_has_several_colors() {
        assert_eq!(colors(cutting_mat), 3);
        assert!(colors(tool_board) >= 3);
        assert_eq!(colors(granite), 3);
        assert_eq!(colors(striped_cloth), 3);
        assert_eq!(colors(wallpaper), 3);
        assert!(colors(|place| windows(place, [0.5; 3], 0.0)) > 3);
    }

    #[test]
    fn only_the_leaves_behind_the_windows_move() {
        let wall = [0.5; 3];
        let changes = |place| windows(place, wall, 0.0) != windows(place, wall, 1.5);
        let places = || (0..200).map(|step| f64::from(step) * 0.004);
        assert!(places().any(|at| changes([at, 0.6])));
        assert!(!places().any(|at| changes([at, 0.1])));
    }
}
