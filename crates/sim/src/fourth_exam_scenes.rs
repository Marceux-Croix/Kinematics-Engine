//! The patterns of the scenes of the fourth final test of the scene trial. No part of the
//! program was tuned on them.
//!
//! Places on the table are in lengths of the arm. On the wall, the first value is the angle
//! about the arm in radians and the second is the height in lengths of the arm.
//!
//! Every pattern gets its fine texture from smooth random values, so that no large area
//! has one flat color.

mod bookshelf;
mod kitchen;
mod paint;
mod plants;

pub use bookshelf::{bookshelf, parquet};
pub use kitchen::{countertop, tiled_kitchen};
pub use plants::{pinboard_with_plants, tablecloth};

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Scene;

    type Pattern = fn([f64; 2]) -> paint::Color;

    const PATTERNS: [Pattern; 6] = [
        bookshelf,
        parquet,
        tiled_kitchen,
        countertop,
        |place| pinboard_with_plants(place, 0.0),
        tablecloth,
    ];

    #[test]
    fn no_small_window_of_a_pattern_has_one_flat_color() {
        for (number, pattern) in PATTERNS.iter().enumerate() {
            for window in 0..900 {
                let corner = [
                    f64::from(window % 30) * 0.21 - 3.1,
                    f64::from(window / 30) * 0.05,
                ];
                let first = pattern(corner);
                let differs = (1..36).any(|step| {
                    let at = [f64::from(step % 6), f64::from(step / 6)];
                    pattern([corner[0] + 0.006 * at[0], corner[1] + 0.01 * at[1]]) != first
                });
                assert!(differs, "pattern {number} is flat at {corner:?}");
            }
        }
    }

    #[test]
    fn each_scene_is_found_by_its_name() {
        assert_eq!(Scene::by_name("bookshelf"), Some(Scene::Bookshelf));
        assert_eq!(Scene::by_name("kitchen"), Some(Scene::Kitchen));
        assert_eq!(Scene::by_name("plants"), Some(Scene::Plants));
    }

    #[test]
    fn every_channel_is_between_zero_and_one() {
        for pattern in PATTERNS {
            for step in 0..4000 {
                let place = [
                    f64::from(step % 80) * 0.079 - 3.1,
                    f64::from(step / 80) * 0.037,
                ];
                let color = pattern(place);
                assert!(color.iter().all(|channel| (0.0..=1.0).contains(channel)));
            }
        }
    }
}
