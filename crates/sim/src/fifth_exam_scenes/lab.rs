//! Laboratory shelves with bottles, boxes and cables, and a rubber mat with a printed grid.

use crate::{
    cell_noise::cell_value,
    paint::{Color, grain, lit, smooth},
    scene::WALL_AWAY,
};
use std::f64::consts::{PI, TAU};

/// Height from one shelf board to the next.
const SHELF: f64 = 0.5;
/// Thickness of a shelf board.
const BOARD: f64 = 0.035;
/// Length of the wall around the arm. Things that repeat fit a whole number of times into it,
/// so that the wall has no seam.
const AROUND: f64 = TAU * WALL_AWAY;
/// Width of the place of one thing on a shelf.
const PLACE: f64 = AROUND / 44.0;
/// Distance between the upright rails of the shelves.
const RAILS: f64 = AROUND / 9.0;

/// Shelves on upright rails, with bottles, boxes and coils of cable, and loose cables in front.
pub fn lab_shelves([angle, height]: [f64; 2]) -> Color {
    let along = angle * WALL_AWAY;
    let place = [along, height];
    if let Some(color) = loose_cable(place) {
        return color;
    }
    let shelf = (height / SHELF).floor() as i64;
    let up = height.rem_euclid(SHELF);
    if up < BOARD {
        // White steel, with a bright upper edge.
        let light = 0.72 + 0.3 * up / BOARD + 0.1 * smooth(place, [0.3, 0.02], 170);
        return grain(lit([0.80, 0.81, 0.83], light), place, 0.006, 0.06);
    }
    let slot = (along / PLACE).floor() as i64;
    let pick = |what: i64| cell_value([slot, shelf, what]);
    let x = along.rem_euclid(PLACE) - 0.5 * PLACE + 0.03 * (pick(171) - 0.5);
    let thing = [x, up - BOARD];
    let found = match (pick(172) * 8.0) as u8 {
        0..=2 => bottle(thing, place, [slot, shelf]),
        3..=5 => carton(thing, place, [slot, shelf]),
        6 => coil(thing, place, [slot, shelf]),
        _ => None,
    };
    found.unwrap_or_else(|| back(place, up))
}

/// The painted wall behind the shelves, its rails and the shade below each board.
fn back(place: [f64; 2], up: f64) -> Color {
    let [along, height] = place;
    let rail = (along.rem_euclid(RAILS) - 0.5 * RAILS).abs();
    if rail < 0.025 {
        let is_slot = rail < 0.008 && (height / 0.06).rem_euclid(1.0) < 0.5;
        let color = if is_slot {
            [0.14, 0.15, 0.17]
        } else {
            [0.46, 0.49, 0.53]
        };
        return grain(lit(color, 1.2 - 8.0 * rail), place, 0.006, 0.14);
    }
    let shade = if up > SHELF - 0.1 {
        (up - SHELF + 0.1) * 2.6
    } else {
        0.0
    };
    let rough = smooth(place, [0.016, 0.016], 173);
    let clouds = smooth(place, [0.18, 0.14], 174);
    let light = 0.82 + 0.14 * rough + 0.2 * clouds - shade;
    lit([0.66, 0.70, 0.68], light)
}

/// White paper with a colored head, lines of print and, below them, a bar code.
fn label([x, y]: [f64; 2], half: [f64; 2], which: [i64; 2], place: [f64; 2]) -> Color {
    const HEADS: [Color; 4] = [
        [0.76, 0.14, 0.12],
        [0.10, 0.34, 0.66],
        [0.93, 0.70, 0.08],
        [0.14, 0.50, 0.30],
    ];
    let pick = |what: i64| cell_value([which[0], which[1], what]);
    let (u, v) = (x / half[0], y / half[1]);
    let ink = [0.12, 0.12, 0.14];
    let color = if v > 0.45 {
        HEADS[(pick(175) * HEADS.len() as f64) as usize]
    } else if v > -0.3 {
        let line = (y / 0.018).floor() as i64;
        let is_print = (y / 0.018).rem_euclid(1.0) < 0.5
            && u.abs() < 0.82
            && cell_value([
                (x / 0.011).floor() as i64 + 40 * which[0],
                line,
                176 + which[1],
            ]) < 0.66;
        if is_print { ink } else { [0.92, 0.91, 0.87] }
    } else {
        let bar = (x / 0.006).floor() as i64;
        let is_bar = u.abs() < 0.7 && v > -0.85 && cell_value([bar, which[0], 177]) < 0.5;
        if is_bar { ink } else { [0.92, 0.91, 0.87] }
    };
    grain(color, place, 0.009, 0.06)
}

/// A bottle with shoulders, a neck, a screw cap and a label. It stands on `y` = 0.
fn bottle([x, y]: [f64; 2], place: [f64; 2], which: [i64; 2]) -> Option<Color> {
    const GLASS: [Color; 4] = [
        [0.50, 0.28, 0.10],
        [0.84, 0.86, 0.84],
        [0.24, 0.48, 0.56],
        [0.26, 0.40, 0.22],
    ];
    let pick = |what: i64| cell_value([which[0], which[1], what]);
    let wide = 0.055 + 0.038 * pick(178);
    let body = 0.17 + 0.11 * pick(179);
    let neck = 0.4 * wide;
    let half = if y < body {
        wide
    } else if y < body + 0.05 {
        wide - (wide - neck) * (y - body) / 0.05
    } else {
        neck
    };
    if y >= body + 0.11 || x.abs() > half {
        return None;
    }
    let side = x / half;
    let round = 0.62 + 0.5 * (0.5 * PI * side).cos();
    // A bright upright stripe where the glass mirrors the light.
    let shine = if (side + 0.55).abs() < 0.09 { 0.3 } else { 0.0 };
    if y > body + 0.075 {
        let groove = (x / 0.009).rem_euclid(1.0) < 0.3;
        let cap = if pick(180) < 0.5 {
            [0.18, 0.20, 0.55]
        } else {
            [0.80, 0.24, 0.14]
        };
        let light = round * if groove { 0.75 } else { 1.0 };
        return Some(grain(lit(cap, light), place, 0.008, 0.1));
    }
    let tall = 0.3 * body;
    if (y - 0.5 * body).abs() < tall && x.abs() < 0.86 * wide {
        let paper = label([x, y - 0.5 * body], [0.86 * wide, tall], which, place);
        return Some(lit(paper, 0.45 + 0.55 * round));
    }
    let glass = GLASS[(pick(181) * GLASS.len() as f64) as usize];
    // Liquid fills the lower part.
    let full = body * (0.3 + 0.65 * pick(182));
    let light = round * if y < full { 0.8 } else { 1.1 } + shine;
    Some(grain(lit(glass, light), place, 0.012, 0.09))
}

/// A box of cardboard or of white or blue board, with tape and a label.
fn carton([x, y]: [f64; 2], place: [f64; 2], which: [i64; 2]) -> Option<Color> {
    let pick = |what: i64| cell_value([which[0], which[1], what]);
    let half = 0.075 + 0.04 * pick(183);
    let tall = 0.13 + 0.25 * pick(184);
    if x.abs() > half || y >= tall {
        return None;
    }
    let middle = [0.02 * (pick(185) - 0.5), 0.45 * tall];
    let size = [0.65 * half, 0.045 + 0.02 * pick(186)];
    let on_label = [x - middle[0], y - middle[1]];
    if on_label[0].abs() < size[0] && on_label[1].abs() < size[1] {
        return Some(label(on_label, size, [which[0] + 31, which[1]], place));
    }
    const BOARDS: [Color; 4] = [
        [0.66, 0.49, 0.30],
        [0.62, 0.45, 0.28],
        [0.82, 0.82, 0.80],
        [0.22, 0.34, 0.52],
    ];
    let mut color = BOARDS[(pick(187) * BOARDS.len() as f64) as usize];
    if x.abs() < 0.018 && y > 0.75 * tall {
        color = [0.55, 0.42, 0.22];
    }
    let edge = x.abs() > half - 0.006 || y > tall - 0.008 || (y - 0.75 * tall).abs() < 0.003;
    let fibers = smooth(place, [0.007, 0.022], 188);
    let worn = smooth(place, [0.07, 0.07], 189);
    let light = 0.78 + 0.18 * fibers + 0.2 * worn - if edge { 0.22 } else { 0.0 };
    Some(lit(color, light))
}

/// A coil of cable that lies against the back of the shelf, held by a strap.
fn coil([x, y]: [f64; 2], place: [f64; 2], which: [i64; 2]) -> Option<Color> {
    let pick = |what: i64| cell_value([which[0], which[1], what]);
    if x.abs() < 0.016 && (0.15..0.235).contains(&y) {
        return Some(grain([0.82, 0.66, 0.12], place, 0.008, 0.15));
    }
    // Each turn of the cable lies a little off the others.
    (0..4).find_map(|turn| {
        let shift = 0.012 * (cell_value([which[0], turn, 190]) - 0.5);
        let away = ((x - shift) / 0.095).hypot((y - 0.11 + shift) / 0.085);
        let line = 0.62 + 0.13 * turn as f64;
        let off = (away - line) * 0.09;
        (off.abs() < 0.0048).then(|| {
            let color = if pick(191) < 0.5 {
                [0.10, 0.10, 0.12]
            } else {
                [0.18, 0.30, 0.62]
            };
            grain(lit(color, 1.5 - 120.0 * off.abs()), place, 0.008, 0.2)
        })
    })
}

/// Cables that hang in loose bows before the shelves.
fn loose_cable([along, height]: [f64; 2]) -> Option<Color> {
    const CABLES: [(f64, f64, f64, Color); 3] = [
        (0.93, 0.15, AROUND / 13.0, [0.09, 0.09, 0.10]),
        (0.66, 0.20, AROUND / 8.0, [0.78, 0.46, 0.08]),
        (1.34, 0.11, AROUND / 17.0, [0.52, 0.54, 0.56]),
    ];
    CABLES.iter().find_map(|&(level, drop, span, color)| {
        let part = (along / span + level).rem_euclid(1.0);
        // A clip holds the cable at the top of each bow.
        let from_clip = part.min(1.0 - part) * span;
        if from_clip < 0.016 && (height - level + 0.008).abs() < 0.026 {
            return Some(grain([0.36, 0.38, 0.42], [along, height], 0.006, 0.2));
        }
        let at = level - drop * 4.0 * part * (1.0 - part);
        // The distance across a steep piece is less than the height.
        let slope = 4.0 * drop * (1.0 - 2.0 * part) / span;
        let off = (height - at) / slope.hypot(1.0);
        (off.abs() < 0.0085).then(|| {
            let light = 1.05 + 45.0 * off;
            grain(lit(color, light), [along, height], 0.008, 0.2)
        })
    })
}

/// A gray rubber mat with a printed grid and ruler marks, on a light bench top.
pub fn grid_mat([x, y]: [f64; 2]) -> Color {
    if x.abs() > 1.25 || y.abs() > 0.95 {
        return bench_top([x, y]);
    }
    let speckle = smooth([x, y], [0.008, 0.008], 192);
    let clouds = smooth([x, y], [0.16, 0.16], 193);
    let worn = smooth([x, y], [0.045, 0.03], 194);
    let rubber = lit(
        [0.40, 0.42, 0.44],
        0.76 + 0.22 * speckle + 0.18 * clouds + 0.1 * worn,
    );
    if x.abs() > 1.22 || y.abs() > 0.92 {
        return lit(rubber, 0.65);
    }
    // Distances to the nearest thin line and the nearest thick line.
    let off = |apart: f64| [x, y].map(|at| ((at / apart + 0.5).rem_euclid(1.0) - 0.5) * apart);
    let [thin, thick] = [off(0.1), off(0.5)];
    let is_thick = thick.iter().any(|away| away.abs() < 0.004);
    let is_thin = thin.iter().any(|away| away.abs() < 0.0018);
    // Short marks across the thick lines, as on a ruler.
    let is_tick = [0, 1].iter().any(|&side| {
        let along = [x, y][1 - side];
        thick[side].abs() < 0.018 && ((along / 0.02 + 0.5).rem_euclid(1.0) - 0.5).abs() < 0.09
    });
    // A small printed number beside each crossing of two thick lines.
    let crossing = [x, y].map(|at| (at / 0.5).round() as i64);
    let in_number = (0.012..0.062).contains(&thick[0]) && (0.012..0.042).contains(&thick[1]);
    let is_number = in_number
        && cell_value([
            (thick[0] / 0.009) as i64 + 9 * crossing[0],
            (thick[1] / 0.009) as i64 + 9 * crossing[1],
            195,
        ]) < 0.55;
    if is_thick || is_number || is_tick {
        lit([0.90, 0.90, 0.84], 0.8 + 0.3 * worn)
    } else if is_thin {
        lit([0.70, 0.72, 0.72], 0.8 + 0.3 * worn)
    } else {
        rubber
    }
}

/// A pale laminate with small flecks.
fn bench_top([x, y]: [f64; 2]) -> Color {
    let fleck = smooth([x, y], [0.012, 0.012], 196);
    let clouds = smooth([x, y], [0.11, 0.09], 197);
    let color = if fleck > 0.72 {
        [0.46, 0.46, 0.44]
    } else {
        [0.80, 0.78, 0.72]
    };
    grain(lit(color, 0.84 + 0.26 * clouds), [x, y], 0.006, 0.09)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn shows(thing: impl Fn([f64; 2]) -> Option<Color>) -> usize {
        (0..1600)
            .filter(|step| {
                let x = f64::from(step % 40) * 0.006 - 0.12;
                thing([x, f64::from(step / 40) * 0.011]).is_some()
            })
            .count()
    }

    #[test]
    fn bottles_boxes_and_coils_stay_on_their_shelf() {
        for slot in 0..30 {
            let which = [slot, 1];
            assert!(shows(|at| bottle(at, at, which)) > 100);
            assert!(shows(|at| carton(at, at, which)) > 200);
            assert!(shows(|at| coil(at, at, which)) > 50);
            let above = [0.0, SHELF - BOARD];
            assert_eq!(bottle(above, above, which), None);
            assert_eq!(carton(above, above, which), None);
            assert_eq!(coil(above, above, which), None);
        }
    }

    #[test]
    fn the_cables_cross_every_part_of_the_wall() {
        for step in 0..50 {
            let along = f64::from(step) * 0.21 - 5.0;
            let found = (0..1500).any(|up| loose_cable([along, f64::from(up) * 0.001]).is_some());
            assert!(found, "no cable at {along}");
        }
    }

    #[test]
    fn the_grid_lines_are_thin() {
        let bright = (0..1000)
            .filter(|step| grid_mat([f64::from(*step) * 0.0005 + 0.0203, 0.233])[0] > 0.55)
            .count();
        assert!((20..200).contains(&bright), "{bright}");
    }
}
