//! The pixels near anything that moves.

/// Lone pixels that change are noise. More than this many near each other are not.
const NOISE: u32 = 6;

/// Marks each pixel that has moving pixels within `reach` columns and rows.
pub fn near_moving(
    [width, height]: [usize; 2],
    moves: impl Fn(usize, usize) -> bool,
    reach: usize,
) -> Vec<bool> {
    // Count of moving pixels above and to the left of each corner.
    let row = width + 1;
    let mut counts = vec![0_u32; row * (height + 1)];
    for y in 0..height {
        for x in 0..width {
            counts[(y + 1) * row + x + 1] =
                u32::from(moves(x, y)) + counts[y * row + x + 1] + counts[(y + 1) * row + x]
                    - counts[y * row + x];
        }
    }
    let near = |x: usize, y: usize| {
        let (left, right) = (x.saturating_sub(reach), (x + reach + 1).min(width));
        let (top, low) = (
            y.saturating_sub(reach) * row,
            (y + reach + 1).min(height) * row,
        );
        counts[low + right] + counts[top + left] - counts[top + right] - counts[low + left] > NOISE
    };
    (0..width * height)
        .map(|index| near(index % width, index / width))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_moving_patch_counts_and_a_lone_pixel_does_not() {
        let patch = |x: usize, y: usize| (30..34).contains(&x) && (20..24).contains(&y);
        let near = near_moving([80, 50], |x, y| patch(x, y) || (x, y) == (60, 40), 5);
        assert!(near[21 * 80 + 27]);
        assert!(!near[21 * 80 + 24]);
        assert!(!near[40 * 80 + 60]);
    }
}
