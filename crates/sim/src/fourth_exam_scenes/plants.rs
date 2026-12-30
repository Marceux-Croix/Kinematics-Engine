//! A pinboard wall with potted plants whose leaves sway, and a checked tablecloth.

use crate::paint::{Color, grain, lit, smooth};
use crate::{cell_noise::cell_value, scene::WALL_AWAY};
use std::f64::consts::TAU;

/// Height of the upper edge of the pinboard.
const TOP: f64 = 1.5;
/// Height of the upper edge of a pot.
const POT: f64 = 0.3;
/// Number of plants around the whole wall.
const PLANTS: f64 = 4.0;
/// Number of leaves of one plant.
const LEAVES: i64 = 15;

/// A pinboard with notes, and plants in pots before it. `time` is in seconds.
pub fn pinboard_with_plants([angle, height]: [f64; 2], time: f64) -> Color {
    let apart = TAU / PLANTS;
    let plant = (angle / apart).floor() as i64;
    let across = (angle.rem_euclid(apart) - 0.5 * apart) * WALL_AWAY;
    let place = [angle * WALL_AWAY, height];
    leaves(plant, [across, height], time)
        .or_else(|| pot([across, height], place))
        .or_else(|| note([angle, height]))
        .unwrap_or_else(|| board(place))
}

/// The cork of the pinboard, its wood frame and the painted wall above.
fn board(place: [f64; 2]) -> Color {
    let height = place[1];
    if height > TOP + 0.05 {
        let clouds = smooth(place, [0.09, 0.09], 62);
        return grain(
            lit([0.82, 0.80, 0.72], 0.9 + 0.16 * clouds),
            place,
            0.012,
            0.06,
        );
    }
    if height > TOP {
        let fibers = smooth(place, [0.15, 0.006], 63);
        return lit([0.48, 0.33, 0.20], 0.75 + 0.45 * fibers);
    }
    let grains = smooth(place, [0.018, 0.018], 64);
    let clouds = smooth(place, [0.1, 0.1], 65);
    let cork = lit([0.70, 0.52, 0.33], 0.62 + 0.55 * grains + 0.2 * clouds);
    grain(cork, place, 0.007, 0.15)
}

/// Sheets of paper with written lines, each held by a pin.
fn note([angle, height]: [f64; 2]) -> Option<Color> {
    let apart = TAU / 12.0;
    let row = (height / 0.45).floor() as i64;
    let column = (angle / apart).floor() as i64;
    let pick = |what: i64| cell_value([column, row, what]);
    if !(0..3).contains(&row) || pick(66) < 0.4 {
        return None;
    }
    let across = (angle.rem_euclid(apart) - 0.5 * apart) * WALL_AWAY + 0.12 * (pick(67) - 0.5);
    let up = height.rem_euclid(0.45) - 0.22 - 0.06 * (pick(68) - 0.5);
    // Each sheet hangs a little askew.
    let tilt = 0.3 * (pick(69) - 0.5);
    let (x, y) = (across + tilt * up, up - tilt * across);
    let half = [0.09 + 0.06 * pick(70), 0.09 + 0.07 * pick(71)];
    if x.abs() > half[0] || y.abs() > half[1] {
        return None;
    }
    let place = [angle * WALL_AWAY, height];
    if x.hypot(y - half[1] + 0.025) < 0.016 {
        return Some(grain([0.74, 0.16, 0.14], place, 0.008, 0.2));
    }
    const PAPERS: [Color; 4] = [
        [0.91, 0.89, 0.82],
        [0.93, 0.84, 0.48],
        [0.70, 0.80, 0.86],
        [0.90, 0.72, 0.70],
    ];
    let line = ((y + half[1]) / 0.03).floor() as i64;
    let is_written = line < (2.0 * half[1] / 0.03) as i64 - 2
        && ((y + half[1]) / 0.03).rem_euclid(1.0) < 0.35
        && x.abs() < 0.8 * half[0]
        && cell_value([(x / 0.017).floor() as i64, line + 20 * row, 72 + column]) < 0.7;
    let paper = PAPERS[(pick(73) * PAPERS.len() as f64) as usize];
    let color = if is_written {
        [0.22, 0.24, 0.38]
    } else {
        paper
    };
    Some(grain(color, place, 0.014, 0.07))
}

/// A clay pot with a rim.
fn pot([across, height]: [f64; 2], place: [f64; 2]) -> Option<Color> {
    let is_rim = height > POT - 0.06;
    let half = if is_rim { 0.19 } else { 0.11 + 0.2 * height };
    if height >= POT || across.abs() > half {
        return None;
    }
    let side = across / half;
    let light = 1.08 - 0.4 * (side + 0.25) * (side + 0.25) + if is_rim { 0.1 } else { 0.0 };
    Some(grain(lit([0.70, 0.36, 0.23], light), place, 0.011, 0.14))
}

/// The stems and leaves of one plant. Higher leaves sway farther.
fn leaves(plant: i64, [across, height]: [f64; 2], time: f64) -> Option<Color> {
    if across.abs() > 0.65 || !(POT..1.45).contains(&height) {
        return None;
    }
    let plant = plant.rem_euclid(PLANTS as i64);
    let mut seen = None;
    // A later leaf is in front of an earlier one.
    for leaf in 0..LEAVES {
        let pick = |what: i64| cell_value([leaf, plant, what]);
        let phase = TAU * pick(74);
        let mut center = [0.8 * (pick(75) - 0.5), POT + 0.14 + 0.68 * pick(76)];
        let sway = (center[1] - POT) * (0.8 * time + 0.3 * phase).sin();
        center[0] += 0.04 * sway;
        center[1] += 0.012 * (1.3 * time + phase).sin();
        // The leaf points away from the middle of the pot.
        let out = [center[0], center[1] - POT + 0.05];
        let length = out[0].hypot(out[1]);
        let way = [out[0] / length, out[1] / length];
        let from = [across - center[0], height - center[1]];
        let along = from[0] * way[0] + from[1] * way[1];
        let side = from[1] * way[0] - from[0] * way[1];
        let (long, wide) = (0.10 + 0.07 * pick(77), 0.04 + 0.03 * pick(78));
        let here = [along + 3.0 * leaf as f64, side + plant as f64];
        if (along / long).powi(2) + (side / wide).powi(2) < 1.0 {
            let is_vein = side.abs() < 0.004
                || (((along - side.abs()) / 0.035).rem_euclid(1.0) < 0.1
                    && side.abs() < 0.7 * wide);
            let clouds = smooth(here, [0.03, 0.02], 79);
            let light = 0.65 + 0.5 * pick(80) + 0.3 * clouds + if side > 0.0 { 0.15 } else { 0.0 };
            let color = if is_vein {
                [0.52, 0.66, 0.30]
            } else {
                [0.20, 0.42, 0.21]
            };
            seen = Some(grain(lit(color, light), here, 0.008, 0.1));
        } else {
            // The stem goes from the soil to the middle of the leaf.
            let rise = [center[0], center[1] - POT];
            let at = [across, height - POT];
            let part = ((at[0] * rise[0] + at[1] * rise[1]) / (rise[0].powi(2) + rise[1].powi(2)))
                .clamp(0.0, 1.0);
            if (at[0] - part * rise[0]).hypot(at[1] - part * rise[1]) < 0.007 {
                seen = Some(grain([0.30, 0.36, 0.16], here, 0.008, 0.2));
            }
        }
    }
    seen
}

/// A woven cloth: wide green bands in both directions and thin red lines.
pub fn tablecloth([x, y]: [f64; 2]) -> Color {
    const APART: f64 = 0.17;
    let in_band = [x, y].map(|at| (at / APART).rem_euclid(1.0) < 0.42);
    let on_line = [x, y].map(|at| ((at / APART - 0.71).rem_euclid(1.0)) < 0.045);
    let base = match in_band {
        [true, true] => [0.30, 0.44, 0.34],
        [false, false] => [0.89, 0.85, 0.73],
        _ => [0.60, 0.65, 0.53],
    };
    let color = match on_line {
        [false, false] => base,
        _ => [0.70, 0.35, 0.25],
    };
    // Threads in both directions, and soft folds.
    let threads = smooth([x, y], [0.05, 0.004], 81) + smooth([x, y], [0.004, 0.05], 82);
    let folds = smooth([x, y], [0.28, 0.2], 83);
    lit(color, 0.80 + 0.13 * threads + 0.14 * folds)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn places() -> impl Iterator<Item = [f64; 2]> {
        (0..6000).map(|step| {
            [
                f64::from(step % 100) * 0.063 - 3.1,
                f64::from(step / 100) * 0.03,
            ]
        })
    }

    #[test]
    fn only_the_leaves_and_stems_move() {
        let changes = |place| pinboard_with_plants(place, 0.0) != pinboard_with_plants(place, 3.0);
        assert!(places().filter(|&place| changes(place)).count() > 50);
        assert!(!places().any(|[angle, height]| {
            (!(POT..1.45).contains(&height)) && changes([angle, height])
        }));
    }

    #[test]
    fn the_leaves_move_slowly() {
        let moved = places()
            .filter(|&place| {
                pinboard_with_plants(place, 0.0) != pinboard_with_plants(place, 1.0 / 30.0)
            })
            .count();
        let swayed = places()
            .filter(|&place| pinboard_with_plants(place, 0.0) != pinboard_with_plants(place, 3.0))
            .count();
        assert!(moved < swayed, "{moved} {swayed}");
    }

    #[test]
    fn the_cloth_repeats_its_checks() {
        let green = |place| tablecloth(place)[1] > tablecloth(place)[0];
        assert!(green([0.03, 0.03]) && green([0.2, 0.2]));
        assert!(!green([0.1, 0.1]));
    }
}
