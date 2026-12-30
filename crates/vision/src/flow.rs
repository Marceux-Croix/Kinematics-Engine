//! Follows one patch from one picture to another (Lucas and Kanade, 1981, with
//! the coarse-to-fine search of Bouguet). The patch may also turn, stretch and
//! change in brightness.

use crate::Gray;

/// Half the width of the compared patch, in pixels.
pub(crate) const REACH: i32 = 7;
/// The spread of the weights around the middle of a patch, in square pixels.
pub(crate) const SPREAD: f32 = 40.0;
/// Most improvement steps at one picture size.
const STEPS: usize = 20;

/// How a patch lies in the new picture: its place and a 2 by 2 stretch.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Patch {
    /// The center, in pixels, with pixel centers at whole numbers.
    pub place: [f32; 2],
    /// The stretch and turn as `[a, b, c, d]`: the offset `(x, y)` from the center goes to
    /// `(a x + b y, c x + d y)`.
    pub shape: [f32; 4],
}

impl Patch {
    /// A patch at `place` that is not stretched or turned.
    pub fn at(place: [f32; 2]) -> Self {
        Self {
            place,
            shape: [1.0, 0.0, 0.0, 1.0],
        }
    }
}

/// Finds the patch around `from` in the new picture, starting from `guess`.
/// Returns the patch and how alike the two are, up to 1.
pub fn follow(old: &[Gray], new: &[Gray], from: [f32; 2], guess: Patch) -> Option<(Patch, f32)> {
    let mut patch = guess;
    for level in (0..old.len()).rev() {
        let scale = 1.0 / (1 << level) as f32;
        // Halving moves pixel centers by half a pixel of the smaller picture.
        let down = |place: [f32; 2]| place.map(|value| (value + 0.5) * scale - 0.5);
        let up = |place: [f32; 2]| place.map(|value| (value + 0.5) / scale - 0.5);
        let mut small = Patch {
            place: down(patch.place),
            ..patch
        };
        refine(
            &old[level],
            &new[level],
            down(from),
            &mut small,
            level == 0,
            SPREAD,
        )?;
        patch = Patch {
            place: up(small.place),
            ..small
        };
    }
    let inside = |value: f32, side: usize| value > 3.0 && value < side as f32 - 4.0;
    let visible = inside(patch.place[0], new[0].width) && inside(patch.place[1], new[0].height);
    visible.then(|| (patch, likeness(&old[0], &new[0], from, &patch)))
}

/// The offsets of all pixels of a patch from its center.
fn offsets() -> impl Iterator<Item = (f32, f32)> {
    (-REACH..=REACH).flat_map(|y| (-REACH..=REACH).map(move |x| (x as f32, y as f32)))
}

/// How much a pixel at this offset from the center counts.
fn weight(x: f32, y: f32, spread: f32) -> f64 {
    f64::from((-(x * x + y * y) / spread).exp())
}

/// Where the offset `(x, y)` from the center of a patch lies in the new picture.
pub(crate) fn spot(patch: &Patch, x: f32, y: f32) -> (f32, f32) {
    let [a, b, c, d] = patch.shape;
    (
        patch.place[0] + a * x + b * y,
        patch.place[1] + c * x + d * y,
    )
}

/// Least squares for place, brightness and contrast together, and with `stretch` also for the
/// shape. `spread` tells how slowly the weight falls from the middle of the patch to its sides.
pub(crate) fn refine(
    old: &Gray,
    new: &Gray,
    from: [f32; 2],
    patch: &mut Patch,
    stretch: bool,
    spread: f32,
) -> Option<()> {
    const ALL: usize = 8;
    let (mut gain, mut bias) = (1.0_f32, 0.0_f32);
    let size = if stretch { ALL } else { 4 };
    for _ in 0..STEPS {
        let mut square = [[0.0_f64; ALL]; ALL];
        let mut pull = [0.0_f64; ALL];
        for (x, y) in offsets() {
            let (px, py) = spot(patch, x, y);
            let was = old.sample(from[0] + x, from[1] + y);
            let error = gain * was + bias - new.sample(px, py);
            let [dx, dy] = new.slope(px, py);
            let effect = [dx, dy, -was, -1.0, dx * x, dx * y, dy * x, dy * y].map(f64::from);
            let weight = weight(x, y, spread);
            for i in 0..size {
                pull[i] += weight * effect[i] * f64::from(error);
                for j in 0..size {
                    square[i][j] += weight * effect[i] * effect[j];
                }
            }
        }
        let change = solve(&mut square, &mut pull, size)?;
        patch.place[0] += change[0] as f32;
        patch.place[1] += change[1] as f32;
        gain += change[2] as f32;
        bias += change[3] as f32;
        if stretch {
            for (value, change) in patch.shape.iter_mut().zip(&change[4..]) {
                *value += *change as f32;
            }
        }
        let strayed = patch.place[0].is_nan()
            || patch.place[0] < -20.0
            || patch.place[1] < -20.0
            || patch.shape.iter().any(|value| value.abs() > 3.0);
        if strayed {
            return None;
        }
        if change[0].hypot(change[1]) < 0.003 {
            break;
        }
    }
    Some(())
}

/// Gaussian elimination with row exchange. `None` for a patch with no detail.
fn solve<const N: usize>(
    square: &mut [[f64; N]; N],
    right: &mut [f64; N],
    size: usize,
) -> Option<[f64; N]> {
    for column in 0..size {
        let best = (column..size).max_by(|&a, &b| {
            let value = |row: usize| square[row][column].abs();
            value(a).total_cmp(&value(b))
        })?;
        if square[best][column].abs() < 1e-6 {
            return None;
        }
        square.swap(column, best);
        right.swap(column, best);
        for row in column + 1..size {
            let factor = square[row][column] / square[column][column];
            let above = square[column];
            for (value, above) in square[row].iter_mut().zip(above).skip(column) {
                *value -= factor * above;
            }
            right[row] -= factor * right[column];
        }
    }
    let mut answer = [0.0; N];
    for row in (0..size).rev() {
        let known: f64 = (row + 1..size).map(|i| square[row][i] * answer[i]).sum();
        answer[row] = (right[row] - known) / square[row][row];
    }
    Some(answer)
}

/// Correlation of the two patches, which ignores brightness and contrast.
pub(crate) fn likeness(old: &Gray, new: &Gray, from: [f32; 2], patch: &Patch) -> f32 {
    let pairs: Vec<(f32, f32)> = offsets()
        .map(|(x, y)| {
            let (px, py) = spot(patch, x, y);
            (old.sample(from[0] + x, from[1] + y), new.sample(px, py))
        })
        .collect();
    let count = pairs.len() as f32;
    let middle_old = pairs.iter().map(|p| p.0).sum::<f32>() / count;
    let middle_new = pairs.iter().map(|p| p.1).sum::<f32>() / count;
    let (mut both, mut olds, mut news) = (0.0, 1e-6, 1e-6);
    for (a, b) in pairs {
        let (a, b) = (a - middle_old, b - middle_new);
        both += a * b;
        olds += a * a;
        news += b * b;
    }
    both / (olds * news).sqrt()
}
