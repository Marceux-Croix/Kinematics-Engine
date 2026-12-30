//! A pegboard wall with hanging tools, and a scratched wooden workbench.

use crate::{
    cell_noise::cell_value,
    paint::{Color, grain, lit, off_segment, smooth},
    scene::WALL_AWAY,
};
use std::f64::consts::TAU;

/// Height of the upper edge of the pegboard.
const TOP: f64 = 1.45;
/// Height of one row of tools.
const ROW: f64 = 0.64;
/// Number of places for a tool around the whole wall.
const PLACES: f64 = 30.0;
/// Distance between the holes of the pegboard. A whole number of holes goes around the wall.
const HOLES: f64 = TAU * WALL_AWAY / 164.0;

const STEEL: Color = [0.62, 0.64, 0.67];
const DARK_STEEL: Color = [0.30, 0.31, 0.34];
const WOOD: Color = [0.68, 0.47, 0.25];
const GRIPS: [Color; 5] = [
    [0.76, 0.16, 0.12],
    [0.12, 0.30, 0.62],
    [0.90, 0.68, 0.10],
    [0.14, 0.14, 0.16],
    [0.18, 0.48, 0.28],
];

/// A pegboard with tools on hooks, and a painted block wall above it.
pub fn pegboard([angle, height]: [f64; 2]) -> Color {
    let along = angle * WALL_AWAY;
    let place = [along, height];
    if height >= TOP {
        return above(place);
    }
    let apart = TAU / PLACES;
    let row = (height / ROW).floor() as i64;
    // The upper row is shifted, so that the tools do not stand in columns.
    let shifted = angle + 0.5 * apart * row as f64;
    let column = ((shifted / apart).floor() as i64).rem_euclid(PLACES as i64);
    let across = (shifted.rem_euclid(apart) - 0.5 * apart) * WALL_AWAY;
    let up = height - row as f64 * ROW;
    let kind = (cell_value([column, row, 101]) * 7.0) as u8;
    let grip = GRIPS[(cell_value([column, row, 102]) * GRIPS.len() as f64) as usize];
    if let Some(color) = tool(kind, grip, [across, up], place) {
        return color;
    }
    // The light comes from the upper left, so a tool throws its shadow to the lower right.
    let in_shadow = tool(kind, grip, [across - 0.014, up + 0.018], place).is_some();
    lit(board(place), if in_shadow { 0.62 } else { 1.0 })
}

/// Painted blocks above a wooden strip.
fn above(place: [f64; 2]) -> Color {
    let [along, height] = place;
    if height < TOP + 0.06 {
        let fibers = smooth(place, [0.14, 0.007], 103);
        return lit([0.52, 0.36, 0.21], 0.72 + 0.5 * fibers);
    }
    let row = (height / 0.16).floor();
    let shifted = along / (TAU * WALL_AWAY / 32.0) + 0.5 * row.rem_euclid(2.0);
    let joint = shifted.rem_euclid(1.0) < 0.03 || (height / 0.16).rem_euclid(1.0) < 0.07;
    let rough = smooth(place, [0.014, 0.014], 104);
    let clouds = smooth(place, [0.12, 0.08], 105);
    let tone = cell_value([shifted.floor() as i64, row as i64, 106]);
    let light = 0.72 + 0.2 * rough + 0.2 * clouds + 0.12 * tone - if joint { 0.2 } else { 0.0 };
    lit([0.74, 0.75, 0.72], light)
}

/// Brown hardboard with a grid of holes.
fn board(place: [f64; 2]) -> Color {
    let from_hole = place.map(|at| ((at / HOLES).rem_euclid(1.0) - 0.5) * HOLES);
    let away = from_hole[0].hypot(from_hole[1]);
    if away < 0.010 {
        return grain([0.20, 0.14, 0.09], place, 0.006, 0.2);
    }
    // The lower edge of each hole catches the light.
    let rim = if away < 0.015 && from_hole[1] < 0.0 {
        0.18
    } else {
        0.0
    };
    let fibers = smooth(place, [0.011, 0.011], 107);
    let clouds = smooth(place, [0.2, 0.15], 108);
    let light = 0.80 + 0.16 * fibers + 0.22 * clouds + rim;
    grain(lit([0.72, 0.57, 0.38], light), place, 0.005, 0.08)
}

/// The tool at a place `across` from the middle of its slot and `up` from the foot of its row.
/// About one place out of seven is empty.
fn tool(kind: u8, grip: Color, [across, up]: [f64; 2], place: [f64; 2]) -> Option<Color> {
    let at = [across, up];
    let line = |from, to, half: f64| off_segment(at, from, to) < half;
    let steel = |color: Color| {
        let shine = 1.0 + 0.3 * (1.0 - ((across + 0.012) / 0.014).abs()).max(0.0);
        grain(lit(color, shine), place, 0.008, 0.14)
    };
    let wood = || {
        let fibers = smooth(place, [0.005, 0.08], 109);
        lit(WOOD, 0.75 + 0.4 * fibers - 2.0 * across)
    };
    let painted = || grain(lit(grip, 1.0 - 4.0 * across), place, 0.01, 0.12);
    // The hook that holds the tool.
    if kind < 6 && line([0.0, 0.555], [0.0, 0.585], 0.007) {
        return Some(steel(DARK_STEEL));
    }
    match kind {
        // A hammer.
        0 => {
            if across.abs() < 0.085 && (0.45..0.54).contains(&up) {
                Some(steel(DARK_STEEL))
            } else {
                line([0.0, 0.11], [0.0, 0.46], 0.022).then(wood)
            }
        }
        // A wrench with an open jaw at the top and a ring at the foot.
        1 => {
            let jaw = across.hypot(up - 0.50);
            let ring = across.hypot(up - 0.13);
            let is_jaw = (0.027..0.062).contains(&jaw) && !(across.abs() < 0.023 && up > 0.50);
            let is_ring = (0.022..0.048).contains(&ring);
            let is_shaft = across.abs() < 0.019 && (0.17..0.45).contains(&up);
            (is_jaw || is_ring || is_shaft).then(|| steel(STEEL))
        }
        // Two screwdrivers side by side.
        2 => [(-0.07, 0.09), (0.07, 0.19)]
            .iter()
            .find_map(|&(middle, foot)| {
                let x = across - middle;
                if x.abs() < 0.030 && (0.37..0.56).contains(&up) {
                    let is_groove = (x / 0.015).rem_euclid(1.0) < 0.22;
                    Some(lit(painted(), if is_groove { 0.7 } else { 1.0 }))
                } else {
                    (x.abs() < 0.009 && (foot..0.37).contains(&up)).then(|| steel(STEEL))
                }
            }),
        // A hand saw: a wooden grip above a blade with teeth.
        3 => {
            let grip_away = (across / 0.085).hypot((up - 0.47) / 0.085);
            if grip_away < 1.0 {
                return (grip_away > 0.45).then(wood);
            }
            let tooth = (up / 0.022).rem_euclid(1.0) * 0.012;
            let narrow = 0.035 + 0.13 * (up - 0.06);
            let is_blade = (0.06..0.40).contains(&up) && (-0.05..narrow - tooth).contains(&across);
            is_blade.then(|| steel(STEEL))
        }
        // Pliers: two grips that cross at a pin.
        4 => {
            if across.hypot(up - 0.37) < 0.017 {
                return Some(steel(DARK_STEEL));
            }
            let legs = line([-0.070, 0.13], [0.012, 0.37], 0.019)
                || line([0.070, 0.13], [-0.012, 0.37], 0.019);
            if legs && up < 0.33 {
                return Some(painted());
            }
            let jaws = line([-0.012, 0.37], [0.022, 0.51], 0.013)
                || line([0.012, 0.37], [-0.022, 0.51], 0.013);
            (legs || jaws).then(|| steel(STEEL))
        }
        // A coil of cord.
        5 => {
            let away = across.hypot(up - 0.43);
            let is_coil = (0.075..0.135).contains(&away);
            is_coil.then(|| {
                let strand = ((away / 0.015).rem_euclid(1.0) - 0.5).abs();
                lit(painted(), 1.25 - 1.1 * strand)
            })
        }
        _ => None,
    }
}

/// A workbench of planks with grain, knots, scratches and old spots of paint.
pub fn scratched_bench([x, y]: [f64; 2]) -> Color {
    const PLANK: f64 = 0.27;
    let plank = (y / PLANK).floor() as i64;
    let across = y.rem_euclid(PLANK);
    let tone = cell_value([plank, 0, 110]);
    if across < 0.006 {
        return grain([0.24, 0.16, 0.09], [x, y], 0.009, 0.3);
    }
    let bend = 0.05 * smooth([x + 7.0 * tone, y], [0.3, 0.1], 111);
    let rings = smooth([x, y + bend], [0.22, 0.012], 112);
    let fibers = smooth([x, y + bend], [0.05, 0.004], 113);
    let wear = smooth([x, y], [0.14, 0.14], 114);
    let light = 0.55 + 0.14 * tone + 0.34 * rings + 0.16 * fibers + 0.18 * wear;
    let mut color = lit([0.72, 0.53, 0.33], light);
    if let Some(spot) = spot([x, y]) {
        color = spot;
    }
    for layer in [0, 1] {
        if let Some(change) = scratch([x, y], layer) {
            color = lit(color, change);
        }
    }
    grain(color, [x, y], 0.006, 0.08)
}

/// Knots of the wood and spots of paint, at most one in each square of the bench.
fn spot([x, y]: [f64; 2]) -> Option<Color> {
    const CELL: f64 = 0.2;
    let cell = [(x / CELL).floor() as i64, (y / CELL).floor() as i64];
    let pick = |what: i64| cell_value([cell[0], cell[1], what]);
    let center = [pick(115), pick(116)].map(|at| 0.3 + 0.4 * at);
    let edge = 0.6 + 0.8 * smooth([x, y], [0.022, 0.022], 117);
    // A knot is long in the direction of the grain.
    let long = if pick(118) < 0.25 { 0.45 } else { 1.0 };
    let away = (long * ((x / CELL).rem_euclid(1.0) - center[0]))
        .hypot((y / CELL).rem_euclid(1.0) - center[1])
        * CELL
        / edge;
    match pick(118) {
        kind if kind < 0.25 && away < 0.008 + 0.022 * pick(119) => {
            let ring = (away / 0.007).rem_euclid(1.0);
            Some(lit([0.34, 0.21, 0.11], 0.75 + 0.6 * ring))
        }
        kind if kind > 0.89 && away < 0.02 + 0.035 * pick(119) => {
            const PAINTS: [Color; 3] = [[0.82, 0.82, 0.78], [0.22, 0.36, 0.52], [0.58, 0.20, 0.16]];
            let paint = PAINTS[(pick(120) * PAINTS.len() as f64) as usize];
            let flakes = smooth([x, y], [0.01, 0.01], 121);
            Some(lit(paint, 0.8 + 0.4 * flakes))
        }
        _ => None,
    }
}

/// Returns how much a scratch changes the light at a place, or `None` without a scratch.
fn scratch([x, y]: [f64; 2], layer: i64) -> Option<f64> {
    const CELL: f64 = 0.16;
    let shifted = [x, y].map(|at| at / CELL + 0.5 * layer as f64);
    let cell = shifted.map(|at| at.floor() as i64);
    let pick = |what: i64| cell_value([cell[0], cell[1], what + 10 * layer]);
    // Most scratches run about along the bench.
    let turn = 1.6 * (pick(130) - 0.5);
    let half = 0.04 + 0.3 * pick(131) * pick(135);
    let way = [half * turn.cos(), half * turn.sin()];
    let middle = [pick(132), pick(133)].map(|at| 0.35 + 0.3 * at);
    let away = off_segment(
        shifted.map(|at| at.rem_euclid(1.0)),
        [middle[0] - way[0], middle[1] - way[1]],
        [middle[0] + way[0], middle[1] + way[1]],
    ) * CELL;
    let is_light = pick(134) < 0.55;
    let depth = 0.4 + 0.6 * pick(136);
    (away < 0.0022).then_some(1.0 + depth * if is_light { 0.45 } else { -0.42 })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_kind_of_tool_has_its_own_shape() {
        let shape = |kind: u8| -> Vec<bool> {
            (0..1200)
                .map(|at| {
                    let place = [
                        f64::from(at % 30) * 0.012 - 0.174,
                        f64::from(at / 30) * 0.015,
                    ];
                    tool(kind, GRIPS[0], place, place).is_some()
                })
                .collect()
        };
        let mut shapes: Vec<Vec<bool>> = (0..6).map(shape).collect();
        assert!(shapes.iter().all(|shape| shape.contains(&true)));
        shapes.sort();
        shapes.dedup();
        assert_eq!(shapes.len(), 6);
        assert!(!shape(6).contains(&true));
    }

    #[test]
    fn scratches_cover_a_small_part_of_the_bench() {
        let scratched = (0..10_000)
            .filter(|step| {
                let place = [f64::from(step % 100) * 0.011, f64::from(step / 100) * 0.013];
                scratch(place, 0).is_some()
            })
            .count();
        assert!((50..1500).contains(&scratched), "{scratched}");
    }
}
