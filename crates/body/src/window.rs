//! Sums over a small square around each pixel.

/// The sum of the values in the square that reaches `radius` pixels to each side of each
/// pixel. Places outside the picture count as zero.
pub(crate) fn sums(values: &[f32], width: usize, radius: usize) -> Vec<f32> {
    let height = values.len() / width;
    let mut across = vec![0.0; values.len()];
    for (row, sums) in values
        .chunks_exact(width)
        .zip(across.chunks_exact_mut(width))
    {
        // A running sum in the longer number type does not drift.
        let mut sum: f64 = row[..radius.min(width)].iter().map(|&v| f64::from(v)).sum();
        for x in 0..width {
            if x + radius < width {
                sum += f64::from(row[x + radius]);
            }
            sums[x] = sum as f32;
            if x >= radius {
                sum -= f64::from(row[x - radius]);
            }
        }
    }
    let mut result = vec![0.0; values.len()];
    for (y, sums) in result.chunks_exact_mut(width).enumerate() {
        let rows = y.saturating_sub(radius)..(y + radius + 1).min(height);
        for row in rows.map(|row| &across[row * width..][..width]) {
            sums.iter_mut()
                .zip(row)
                .for_each(|(sum, value)| *sum += value);
        }
    }
    result
}

/// Picks among each value and its eight neighbors.
pub(crate) fn pick(values: &[f32], width: usize, pick: fn(f32, f32) -> f32) -> Vec<f32> {
    let height = values.len() / width;
    let near = |x: usize, y: usize| {
        let rows = y.saturating_sub(1)..(y + 2).min(height);
        let row = |y: usize| values[y * width..][x.saturating_sub(1)..(x + 2).min(width)].iter();
        rows.flat_map(row)
            .copied()
            .fold(values[y * width + x], pick)
    };
    (0..values.len())
        .map(|at| near(at % width, at / width))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sums_and_picks_stop_at_the_edge() {
        let values: Vec<f32> = (0..12).map(|v| v as f32).collect();
        let sums = sums(&values, 4, 1);
        assert_eq!(sums[0], 10.0);
        assert_eq!(sums[5], 45.0);
        assert_eq!(sums[11], 34.0);
        assert_eq!(pick(&values, 4, f32::max)[0], 5.0);
        assert_eq!(pick(&values, 4, f32::min)[11], 6.0);
    }
}
