//! A window wall with half open blinds and a view outside, and a woven runner on a table.

use crate::{
    cell_noise::cell_value,
    paint::{Color, grain, lit, smooth},
    scene::WALL_AWAY,
};
use std::f64::consts::{PI, TAU};

/// Number of windows around the whole wall.
const WINDOWS: f64 = 6.0;
/// Half of the width of the glass.
const HALF: f64 = 0.66;
/// Heights of the lower and upper edges of the glass.
const SILL: f64 = 0.2;
const TOP: f64 = 1.5;
/// Height of the lower edge of the blinds. Below it the view is free.
const BLIND_END: f64 = 0.62;
/// Distance from one slat to the next.
const SLAT: f64 = 0.085;

/// Windows with blinds, between pieces of striped wall. `time` is in seconds.
pub fn window_with_blinds([angle, height]: [f64; 2], time: f64) -> Color {
    let apart = TAU / WINDOWS;
    let across = (angle.rem_euclid(apart) - 0.5 * apart) * WALL_AWAY;
    let place = [angle * WALL_AWAY, height];
    let is_near = across.abs() < HALF + 0.07 && (SILL - 0.07..TOP + 0.07).contains(&height);
    if !is_near {
        return wall(place);
    }
    if across.abs() > HALF || !(SILL..TOP).contains(&height) {
        return frame(place, across);
    }
    // The cords of the blinds.
    if height > BLIND_END && (across.abs() - 0.4).abs() < 0.006 {
        return grain([0.62, 0.60, 0.55], place, 0.008, 0.2);
    }
    if let Some(color) = slat(place) {
        return color;
    }
    if across.abs() < 0.016 || (height - 0.5).abs() < 0.012 {
        return frame(place, across);
    }
    outside(place, time)
}

/// One slat of the blinds, or `None` between two slats.
fn slat(place: [f64; 2]) -> Option<Color> {
    let [along, height] = place;
    if height < BLIND_END - 0.04 {
        return None;
    }
    // The bar at the foot of the blinds.
    if height < BLIND_END {
        return Some(grain([0.70, 0.68, 0.62], place, 0.01, 0.12));
    }
    let part = (height / SLAT).rem_euclid(1.0);
    if part > 0.56 {
        return None;
    }
    // Each slat is curved, and hangs a little unevenly.
    let number = (height / SLAT).floor() as i64;
    let curve = (PI * part / 0.56).sin();
    let uneven = smooth([along, number as f64], [0.3, 1.0], 140);
    let light = 0.66 + 0.26 * curve + 0.14 * uneven + 0.1 * cell_value([number, 0, 141]);
    Some(grain(lit([0.88, 0.85, 0.76], light), place, 0.007, 0.07))
}

/// The painted wood around the glass.
fn frame(place: [f64; 2], across: f64) -> Color {
    let height = place[1];
    let is_sill = (SILL - 0.07..SILL).contains(&height);
    let strokes = smooth(place, [0.2, 0.008], 142);
    let bevel = ((across.abs().max(height - TOP) / 0.018).rem_euclid(1.0) - 0.5).abs();
    let light = 0.80 + 0.14 * strokes + 0.2 * bevel + if is_sill { 0.06 } else { 0.0 };
    grain(lit([0.90, 0.89, 0.85], light), place, 0.006, 0.07)
}

/// Wallpaper with fine upright stripes above a dark wooden rail and panels.
fn wall(place: [f64; 2]) -> Color {
    let [along, height] = place;
    let weave = smooth(place, [0.01, 0.018], 143);
    let clouds = smooth(place, [0.15, 0.2], 144);
    if height < SILL + 0.12 {
        let fibers = smooth(place, [0.008, 0.16], 145);
        let groove = (along / 0.14).rem_euclid(1.0) < 0.07 || height > SILL + 0.09;
        let light = 0.7 + 0.5 * fibers + 0.1 * clouds - if groove { 0.25 } else { 0.0 };
        return lit([0.46, 0.31, 0.20], light);
    }
    let stripe = (along / 0.075).rem_euclid(1.0);
    let base = match stripe {
        part if part < 0.4 => [0.58, 0.62, 0.55],
        part if part < 0.47 => [0.80, 0.76, 0.62],
        _ => [0.68, 0.70, 0.62],
    };
    lit(base, 0.84 + 0.18 * weave + 0.14 * clouds)
}

/// The view: sky with clouds, a house across the way and a bush that sways.
fn outside(place: [f64; 2], time: f64) -> Color {
    if let Some(leaf) = bush(place, time) {
        return leaf;
    }
    let [along, height] = place;
    let house = (along / 0.55).floor() as i64;
    let roof = 0.66 + 0.3 * cell_value([house, 0, 146]);
    if height < roof {
        return facade(place, house, roof - height);
    }
    let cloud = 0.65 * smooth(place, [0.2, 0.08], 147) + 0.35 * smooth(place, [0.05, 0.03], 148);
    let white = ((cloud - 0.4) * 2.5).clamp(0.0, 1.0) as f32;
    let sky = [0.56, 0.72, 0.90].map(|channel: f32| channel * (1.0 - white) + 0.93 * white);
    grain(sky, place, 0.012, 0.025)
}

/// A house with a tiled roof and rows of windows. `below` is the distance below its ridge.
fn facade(place: [f64; 2], house: i64, below: f64) -> Color {
    let [along, height] = place;
    if below < 0.13 {
        let row = (height / 0.028).floor();
        let tile = (along / 0.04 + 0.5 * row.rem_euclid(2.0)).floor() as i64;
        let tone = cell_value([tile, row as i64, 149]);
        return grain(
            lit([0.52, 0.26, 0.20], 0.7 + 0.55 * tone),
            place,
            0.008,
            0.1,
        );
    }
    let cell = [along / 0.14, height / 0.17];
    let [u, v] = cell.map(|at| at.rem_euclid(1.0));
    if (0.25..0.75).contains(&u) && (0.2..0.75).contains(&v) {
        let is_bar = (u - 0.5).abs() < 0.035;
        let lamp = cell_value([cell[0].floor() as i64, cell[1].floor() as i64, 150]);
        let glass = lit([0.24, 0.30, 0.38], 0.6 + 0.9 * lamp + 0.3 * (u + v - 1.0));
        let color = if is_bar { [0.84, 0.83, 0.78] } else { glass };
        return grain(color, place, 0.01, 0.08);
    }
    const PLASTER: [Color; 3] = [[0.80, 0.68, 0.50], [0.70, 0.47, 0.36], [0.72, 0.73, 0.70]];
    let color = PLASTER[(cell_value([house, 1, 151]) * PLASTER.len() as f64) as usize];
    let rough = smooth(place, [0.016, 0.012], 152);
    lit(color, 0.85 + 0.25 * rough)
}

/// Round leaves of a bush below the windows. Higher leaves sway farther.
fn bush([along, height]: [f64; 2], time: f64) -> Option<Color> {
    const CELL: f64 = 0.07;
    let edge = 0.56 + 0.34 * smooth([along, 0.0], [0.22, 1.0], 153);
    if height > edge + 0.1 {
        return None;
    }
    let sway = 0.025 * (height / edge) * (0.7 * time + 2.5 * along).sin();
    let at = [along + sway, height + 0.3 * sway];
    let cell = at.map(|value| (value / CELL).floor() as i64);
    let mut seen = None;
    // A later leaf is in front of an earlier one. Leaves reach into the next cells.
    for dy in -1..=1 {
        for dx in -1..=1 {
            let [i, j] = [cell[0] + dx, cell[1] + dy];
            let pick = |what: i64| cell_value([i, j, what]);
            let center = [(i as f64 + pick(154)) * CELL, (j as f64 + pick(155)) * CELL];
            let turn = PI * pick(156);
            let from = [at[0] - center[0], at[1] - center[1]];
            let long = from[0] * turn.cos() + from[1] * turn.sin();
            let side = from[1] * turn.cos() - from[0] * turn.sin();
            if center[1] < edge && (long / 0.055).hypot(side / 0.03) < 1.0 {
                let light = 0.6 + 0.8 * pick(157) + if side > 0.0 { 0.18 } else { 0.0 };
                let vein = if side.abs() < 0.0035 { 1.35 } else { 1.0 };
                seen = Some(grain(
                    lit([0.22, 0.40, 0.17], light * vein),
                    [long + i as f64, side + j as f64],
                    0.009,
                    0.12,
                ));
            }
        }
    }
    // Between the leaves, low down, it is dark.
    seen.or_else(|| (height < edge - 0.12).then(|| grain([0.10, 0.17, 0.09], at, 0.014, 0.3)))
}

/// A woven runner with colored bands and a fringe, on a dark wooden table.
pub fn woven_runner([x, y]: [f64; 2]) -> Color {
    const HALF_WIDE: f64 = 0.7;
    const HALF_LONG: f64 = 1.3;
    if y.abs() > HALF_WIDE || x.abs() > HALF_LONG + 0.09 {
        return table([x, y]);
    }
    if x.abs() > HALF_LONG {
        let thread = (y / 0.022).floor() as i64;
        let is_thread = (y / 0.022).rem_euclid(1.0) < 0.55
            && x.abs() < HALF_LONG + 0.05 + 0.04 * cell_value([thread, 0, 160]);
        return match is_thread {
            true => grain([0.82, 0.76, 0.62], [x, y], 0.006, 0.18),
            false => table([x, y]),
        };
    }
    // Two threads cross in each square, one on top and then the other.
    const THREAD: f64 = 0.019;
    let cell = [(x / THREAD).floor() as i64, (y / THREAD).floor() as i64];
    let flat = (cell[0] + cell[1]).rem_euclid(2) == 0;
    let part = if flat { y / THREAD } else { x / THREAD };
    let round = (PI * part.rem_euclid(1.0)).sin();
    let band = match (y.abs() / HALF_WIDE * 7.0) as i64 {
        0 | 1 => [0.72, 0.62, 0.46],
        2 => [0.62, 0.26, 0.20],
        3 => [0.80, 0.74, 0.58],
        4 => [0.20, 0.28, 0.42],
        5 => [0.72, 0.62, 0.46],
        _ => [0.62, 0.26, 0.20],
    };
    // Small diamonds repeat along the middle.
    let diamond = ((x / 0.22).rem_euclid(1.0) - 0.5).abs() * 0.22 + y.abs();
    let color = if diamond < 0.08 && diamond > 0.04 {
        [0.30, 0.22, 0.20]
    } else {
        band
    };
    let dye = 0.16 * cell_value([cell[0], cell[1], 161]);
    let folds = smooth([x, y], [0.25, 0.18], 162);
    lit(color, 0.62 + 0.32 * round + dye + 0.14 * folds)
}

/// Dark wood under the runner.
fn table([x, y]: [f64; 2]) -> Color {
    let bend = 0.04 * smooth([x, y], [0.35, 0.12], 163);
    let rings = smooth([x, y + bend], [0.3, 0.013], 164);
    let fibers = smooth([x, y + bend], [0.04, 0.004], 165);
    let gloss = smooth([x, y], [0.3, 0.3], 166);
    lit(
        [0.42, 0.27, 0.17],
        0.55 + 0.45 * rings + 0.2 * fibers + 0.22 * gloss,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn places() -> impl Iterator<Item = [f64; 2]> {
        (0..12_000).map(|step| {
            [
                f64::from(step % 200) * 0.0313 - 3.1,
                f64::from(step / 200) * 0.027,
            ]
        })
    }

    fn changes(place: [f64; 2], time: f64) -> bool {
        window_with_blinds(place, 0.0) != window_with_blinds(place, time)
    }

    #[test]
    fn only_the_leaves_outside_move() {
        assert!(places().filter(|&place| changes(place, 3.0)).count() > 50);
        assert!(!places().any(|[angle, height]| {
            !(SILL..1.0).contains(&height) && changes([angle, height], 3.0)
        }));
    }

    #[test]
    fn the_leaves_move_slowly() {
        let moved = places().filter(|&place| changes(place, 1.0 / 30.0)).count();
        let swayed = places().filter(|&place| changes(place, 3.0)).count();
        assert!(moved < swayed, "{moved} {swayed}");
    }

    #[test]
    fn the_blinds_have_gaps_and_end_above_the_sill() {
        let open = (0..100)
            .filter(|step| slat([0.0, 0.8 + f64::from(*step) * SLAT / 100.0]).is_none())
            .count();
        assert!((35..55).contains(&open), "{open}");
        assert_eq!(slat([0.0, BLIND_END - 0.1]), None);
    }
}
