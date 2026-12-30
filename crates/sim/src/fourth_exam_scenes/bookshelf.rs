//! A wall of bookshelves, and a table of parquet strips in front of it.

use super::paint::{Color, grain, lit, smooth};
use crate::{cell_noise::cell_value, scene::WALL_AWAY};

/// Height from one shelf board to the next.
const SHELF: f64 = 0.58;
/// Thickness of a shelf board.
const BOARD: f64 = 0.045;
/// The books are put in groups of this width.
const GROUP: f64 = 0.5;

/// Shelves with books of different widths, heights and muted colors.
pub fn bookshelf([angle, height]: [f64; 2]) -> Color {
    let along = angle * WALL_AWAY;
    let shelf = (height / SHELF).floor() as i64;
    let up = height.rem_euclid(SHELF);
    if up < BOARD {
        let fibers = smooth([along, up], [0.12, 0.006], 41);
        return lit([0.56, 0.42, 0.27], 0.75 + 0.45 * fibers);
    }
    // The back of the shelf is dark, and darker just below the board above.
    let back = grain(
        lit([0.30, 0.23, 0.17], 1.1 - 0.6 * up / SHELF),
        [along, height],
        0.02,
        0.18,
    );
    let Some(book) = book_at(along, shelf) else {
        return back;
    };
    let pick = |what: i64| cell_value([book.number, shelf, what]);
    let tall = (SHELF - BOARD) * (0.56 + 0.38 * pick(42));
    let above = up - BOARD;
    if above > tall || book.across < 0.04 {
        return back;
    }
    const COVERS: [Color; 8] = [
        [0.52, 0.22, 0.20],
        [0.20, 0.30, 0.44],
        [0.26, 0.38, 0.28],
        [0.72, 0.64, 0.48],
        [0.62, 0.44, 0.22],
        [0.36, 0.25, 0.36],
        [0.24, 0.24, 0.27],
        [0.46, 0.55, 0.57],
    ];
    let cover = COVERS[(pick(43) * COVERS.len() as f64) as usize];
    // A spine is round: it is darker near its two sides.
    let round = 0.72 + 0.34 * (std::f64::consts::PI * book.across).sin();
    let part = above / tall;
    let band = 0.70 + 0.16 * pick(44);
    let is_band = (part - band).abs() < 0.018 || (part - 0.12).abs() < 0.015;
    // The title is a column of small marks.
    let in_title = (0.25..0.75).contains(&book.across) && (0.30..band - 0.08).contains(&part);
    let is_letter = in_title
        && cell_value([
            (book.across * 6.0) as i64 + 8 * book.number,
            (above / 0.014).floor() as i64,
            45 + 8 * shelf,
        ]) < 0.42;
    let color = if is_band || is_letter {
        [0.84, 0.77, 0.58]
    } else {
        cover
    };
    grain(lit(color, round), [along, height], 0.011, 0.14)
}

/// One book, as seen at a place along a shelf.
struct Book {
    /// Different for every book of one shelf.
    number: i64,
    /// Where the place is on the spine, from 0 at one side to 1 at the other side.
    across: f64,
}

/// Returns the book at a place along a shelf, or `None` for a gap.
fn book_at(along: f64, shelf: i64) -> Option<Book> {
    let group = (along / GROUP).floor() as i64;
    let place = along.rem_euclid(GROUP);
    let mut start = 0.0;
    for index in 0..16 {
        let number = 16 * group + index;
        let width = 0.038 + 0.07 * cell_value([number, shelf, 46]);
        let end = (start + width).min(GROUP);
        if place < end {
            let is_gap = cell_value([number, shelf, 47]) < 0.07 || end - start < 0.025;
            return (!is_gap).then_some(Book {
                number,
                across: (place - start) / (end - start),
            });
        }
        start = end;
    }
    None
}

/// Parquet: squares of five narrow strips, turned by a quarter from square to square.
pub fn parquet([x, y]: [f64; 2]) -> Color {
    const SQUARE: f64 = 0.3;
    const STRIPS: f64 = 5.0;
    let square = [(x / SQUARE).floor() as i64, (y / SQUARE).floor() as i64];
    let turned = (square[0] + square[1]).rem_euclid(2) == 1;
    let (along, across) = if turned { (y, x) } else { (x, y) };
    let strips = across.rem_euclid(SQUARE) / SQUARE * STRIPS;
    let strip = strips.floor() as i64;
    let tone = cell_value([5 * square[0] + strip, square[1], 48]);
    let is_joint = strips.rem_euclid(1.0) < 0.05 || along.rem_euclid(SQUARE) < 0.004;
    if is_joint {
        return grain([0.30, 0.20, 0.12], [x, y], 0.01, 0.2);
    }
    let fibers = smooth([along + 3.0 * tone, across], [0.09, 0.005], 49);
    let cloudy = smooth([x, y], [0.06, 0.06], 50);
    let wood = [0.70, 0.52, 0.32];
    lit(wood, 0.66 + 0.34 * tone + 0.22 * fibers + 0.08 * cloudy)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn books_have_different_widths_and_gaps_stay_rare() {
        let mut widths = vec![];
        let mut gaps = 0;
        let mut last = None;
        let mut run = 0;
        for step in 0..5000 {
            let book = book_at(f64::from(step) * 0.001, 1).map(|book| book.number);
            gaps += usize::from(book.is_none());
            if book != last {
                widths.push(run);
                run = 0;
                last = book;
            }
            run += 1;
        }
        widths.sort_unstable();
        widths.dedup();
        assert!(widths.len() > 10);
        assert!((1..1200).contains(&gaps));
    }

    #[test]
    fn neighbor_squares_of_parquet_run_in_different_directions() {
        // A joint between strips runs along x in one square and along y in the next.
        let is_dark = |place| parquet(place)[0] < 0.4;
        assert!((1..100).all(|step| is_dark([f64::from(step) * 0.0029, 0.061])));
        assert!((1..100).all(|step| is_dark([0.361, f64::from(step) * 0.0029])));
    }
}
