//! Some places are less exact than others, and the track says so.

mod common;

use common::*;
use estimator::{find_structure, fit};
use rand::{RngExt, SeedableRng, rngs::StdRng};

const NOISE: f64 = 0.3;
const BLUR: f64 = 4.0;

/// A machine whose places are 4 times less exact in most poses.
fn watch_blurred(seed: u64) -> Case {
    let mut case = watch(seed, 5, 1, NOISE);
    let mut rng = StdRng::seed_from_u64(seed);
    for track in &mut case.seen.tracks {
        track.blur = vec![1.0; track.pixels.len()];
        for pose in 1..track.pixels.len() {
            if rng.random_range(0.0..1.0) < 0.7
                && let Some(pixel) = &mut track.pixels[pose]
            {
                *pixel = pixel.map(|value| value + BLUR * NOISE * gaussian(&mut rng));
                track.blur[pose] = BLUR;
            }
        }
    }
    case
}

#[test]
fn a_blurred_place_does_not_make_a_right_answer_doubtful() {
    for seed in 0..3 {
        let case = watch_blurred(seed);
        let told = fit(&case.seen, &find_structure(&case.seen, NOISE), NOISE).unwrap();
        let mut silent = case.seen.clone();
        silent
            .tracks
            .iter_mut()
            .for_each(|track| track.blur.clear());
        let untold = fit(&silent, &find_structure(&silent, NOISE), NOISE).unwrap();
        println!(
            "machine {seed}: {:.2} px told, {:.2} px not told, axes {:.2?}",
            told.pixel_error,
            untold.pixel_error,
            axis_errors(&case, &told)
        );
        assert!(told.pixel_error < 1.5 * NOISE);
        assert!(untold.pixel_error > 2.0 * NOISE);
        assert!((0..5).all(|motor| doubt_of_motion(&told, motor).is_none()));
        assert!(axis_errors(&case, &told).iter().all(|error| *error < 2.0));
    }
}
