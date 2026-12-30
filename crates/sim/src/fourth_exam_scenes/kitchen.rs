//! A tiled kitchen wall with utensils on a rail, and a speckled countertop.

use crate::paint::{Color, grain, lit, smooth};
use crate::{cell_noise::cell_value, scene::WALL_AWAY};
use std::f64::consts::{PI, TAU};

/// Height of the rail that holds the utensils.
const RAIL: f64 = 1.0;
/// Number of hooks around the whole wall.
const HOOKS: f64 = 11.0;

/// Glazed square tiles with thin joints, and utensils that hang from a rail.
pub fn tiled_kitchen([angle, height]: [f64; 2]) -> Color {
    let along = angle * WALL_AWAY;
    if (height - RAIL).abs() < 0.014 {
        return steel([along, height], (height - RAIL) / 0.014);
    }
    let apart = TAU / HOOKS;
    let hook = (angle / apart).floor() as i64;
    let across = (angle.rem_euclid(apart) - 0.5 * apart) * WALL_AWAY;
    utensil(hook, across, RAIL - height).unwrap_or_else(|| tile([along, height]))
}

/// The tiles of the wall. A whole number of tiles goes around the wall.
fn tile([along, height]: [f64; 2]) -> Color {
    let size = TAU * WALL_AWAY / 40.0;
    let cell = [
        (along / size).floor() as i64,
        (height / size).floor() as i64,
    ];
    let [u, v] = [along, height].map(|at| (at / size).rem_euclid(1.0));
    if u < 0.022 || v < 0.022 {
        return grain([0.58, 0.56, 0.52], [along, height], 0.008, 0.16);
    }
    let tone = cell_value([cell[0], cell[1], 51]);
    let clouds = smooth([along, height], [0.07, 0.05], 52);
    // The glaze shines most near the top left corner and along the edges.
    let shine = (1.0 - (u - 0.3).hypot(v - 0.72) / 0.45).max(0.0);
    let edge = if u.min(v) < 0.07 || u.max(v) > 0.95 {
        0.07
    } else {
        0.0
    };
    let light = 0.86 + 0.14 * tone + 0.12 * clouds + 0.16 * shine * shine + edge;
    grain(lit([0.64, 0.73, 0.70], light), [along, height], 0.012, 0.05)
}

/// Polished steel. `side` is from -1 to 1 across the part.
fn steel(place: [f64; 2], side: f64) -> Color {
    let light = 0.95 + 0.4 * (0.5 * PI * (side + 0.3)).cos() - 0.25;
    grain(lit([0.55, 0.57, 0.60], light), place, 0.006, 0.14)
}

/// The utensil on a hook, at a place `across` from the hook and `drop` below the rail.
fn utensil(hook: i64, across: f64, drop: f64) -> Option<Color> {
    let kind = (cell_value([hook.rem_euclid(HOOKS as i64), 0, 53]) * 5.0) as u8;
    let place = [across + 7.0 * hook as f64, drop];
    let is_wood = kind == 3;
    let paint = |side: f64| match is_wood {
        true => {
            let fibers = smooth(place, [0.005, 0.07], 54);
            lit([0.66, 0.47, 0.27], 0.75 + 0.4 * fibers - 0.1 * side)
        }
        false => steel(place, side),
    };
    // About one hook out of five is empty.
    if kind == 4 || drop < 0.0 {
        return None;
    }
    let handle = across.abs() < 0.017 && drop < 0.27;
    if handle {
        // A ring at the top of the handle goes over the hook.
        let in_ring = (across.hypot(drop - 0.035)) < 0.008;
        return (!in_ring).then(|| paint(across / 0.017));
    }
    match kind {
        // A ladle with a deep round bowl.
        0 => {
            let (x, y) = (across / 0.075, (drop - 0.33) / 0.075);
            (x.hypot(y) < 1.0).then(|| paint(0.6 * x + 0.5 * y))
        }
        // A turner: a flat blade with three slots.
        1 => {
            let is_blade = across.abs() < 0.07 && (0.26..0.43).contains(&drop);
            let is_slot = (0.29..0.39).contains(&drop)
                && ((across + 0.0525) / 0.035).rem_euclid(1.0) < 0.3
                && across.abs() < 0.05;
            (is_blade && !is_slot).then(|| paint(across / 0.07))
        }
        // A whisk: three loops of wire.
        2 => {
            let is_wire = [1.0, 0.62, 0.22].iter().any(|width| {
                let away = (across / (0.078 * width)).hypot((drop - 0.37) / 0.115);
                (away - 1.0).abs() * 0.078 * width.max(0.4) < 0.006
            });
            is_wire.then(|| paint(across / 0.078))
        }
        // A wooden spoon.
        _ => {
            let (x, y) = (across / 0.05, (drop - 0.34) / 0.085);
            (x.hypot(y) < 1.0).then(|| paint(x))
        }
    }
}

/// A light countertop with soft clouds and small round specks of three colors.
pub fn countertop([x, y]: [f64; 2]) -> Color {
    const CELL: f64 = 0.024;
    const SPECKS: [Color; 3] = [[0.24, 0.20, 0.18], [0.60, 0.34, 0.22], [0.94, 0.92, 0.88]];
    let cell = [(x / CELL).floor() as i64, (y / CELL).floor() as i64];
    let pick = |what: i64| cell_value([cell[0], cell[1], what]);
    let center = [pick(55), pick(56)].map(|at| 0.3 + 0.4 * at);
    let away =
        ((x / CELL).rem_euclid(1.0) - center[0]).hypot((y / CELL).rem_euclid(1.0) - center[1]);
    if pick(57) < 0.45 && away < 0.12 + 0.18 * pick(58) {
        let speck = SPECKS[(pick(59) * SPECKS.len() as f64) as usize];
        return grain(speck, [x, y], 0.007, 0.1);
    }
    let clouds = 0.6 * smooth([x, y], [0.13, 0.13], 60) + 0.4 * smooth([x, y], [0.035, 0.035], 61);
    grain(
        lit([0.80, 0.74, 0.63], 0.85 + 0.3 * clouds),
        [x, y],
        0.007,
        0.07,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_joints_between_tiles_are_thin() {
        let size = TAU * WALL_AWAY / 40.0;
        let is_joint = |step: &i32| tile([f64::from(*step) * size / 1000.0, 0.1])[2] < 0.6;
        let joints = (0..1000).filter(is_joint).count();
        assert!((10..60).contains(&joints), "{joints}");
    }

    #[test]
    fn utensils_of_several_kinds_hang_below_the_rail_only() {
        let apart = TAU / HOOKS;
        let shape = |hook: i64| -> Vec<bool> {
            let places = (0..400).map(|at| {
                (
                    f64::from(at % 20) * 0.008 - 0.076,
                    f64::from(at / 20) * 0.025,
                )
            });
            places
                .map(|(across, drop)| utensil(hook, across, drop).is_some())
                .collect()
        };
        let mut shapes: Vec<Vec<bool>> = (0..HOOKS as i64).map(shape).collect();
        shapes.sort();
        shapes.dedup();
        assert!(shapes.len() >= 3);
        assert_eq!(utensil(0, 0.0, -0.1), None);
        let above = [0.5 * apart, RAIL + 0.1];
        assert_eq!(tiled_kitchen(above), tile([above[0] * WALL_AWAY, above[1]]));
    }
}
