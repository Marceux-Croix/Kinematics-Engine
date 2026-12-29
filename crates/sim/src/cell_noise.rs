//! Repeatable random values for the patterns of the scenes.

/// A repeatable value from 0 to 1 for each cell.
pub fn cell_value(cell: [i64; 3]) -> f64 {
    let mixed = cell.iter().fold(0x9E37_79B9_7F4A_7C15_u64, |state, value| {
        let state = (state ^ *value as u64).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        state ^ (state >> 29)
    });
    (mixed >> 11) as f64 / (1_u64 << 53) as f64
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_cell_keeps_its_value_and_neighbors_differ() {
        let value = cell_value([1, 2, 3]);
        assert!((0.0..1.0).contains(&value));
        assert_eq!(value, cell_value([1, 2, 3]));
        assert_ne!(value, cell_value([2, 2, 3]));
    }
}
