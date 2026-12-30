//! Both engines must find the same points in the same pictures.

use crate::{
    Model, TrackerFiles,
    engine::Engine,
    model::Found,
    shrink::{HEIGHT, WIDTH},
};
use std::path::Path;
use vision::Gray;

/// A picture with detail everywhere that repeats nowhere, moved right and down.
fn picture(right: usize, down: usize) -> Gray {
    let value = |x: usize, y: usize| {
        // A scrambled number for each block of 8 by 8 pixels.
        let block = |x: usize, y: usize| {
            let mixed = (x.wrapping_mul(73_856_093) ^ y.wrapping_mul(19_349_663)) % 8191;
            (mixed % 256) as f32
        };
        block((x + 4096 - right) / 8, (y + 4096 - down) / 8)
    };
    Gray {
        width: WIDTH,
        height: HEIGHT,
        values: (0..WIDTH * HEIGHT)
            .map(|i| value(i % WIDTH, i / WIDTH))
            .collect(),
    }
}

/// The files, with the library that `scripts/get-runtime` puts there.
fn files() -> TrackerFiles {
    let folder = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../models/locotrack");
    TrackerFiles::in_folder(&folder).expect("the model files are in the repository")
}

/// Where a loaded model finds the points of the first picture. More points than one run takes,
/// and a number of pictures other than the one that the model files were made with.
fn found(model: &Model, points: &[[f32; 2]]) -> Vec<Vec<Found>> {
    let pictures = [picture(0, 0), picture(12, 5), picture(24, 10)];
    let features = model.features(&pictures).expect("the first model runs");
    let features: Vec<_> = features.iter().collect();
    model
        .find(&features, points)
        .expect("the second model runs")
}

#[test]
fn both_engines_find_the_same_points() {
    // Some points lie at the edge, where the sampling of the network is limited.
    let points: Vec<[f32; 2]> = (0..70)
        .map(|i| [(i % 10) as f32 * 56.0 + 2.0, (i / 10) as f32 * 63.0 + 2.0])
        .collect();
    let files = files();
    let library = files
        .library
        .as_deref()
        .expect("run scripts/get-runtime first");
    let usual = Model::load_with(Engine::OnnxRuntime(library), &files).unwrap();
    let usual = found(&usual, &points);
    let other = found(&Model::load_with(Engine::Rten, &files).unwrap(), &points);
    assert_eq!(usual.len(), points.len());
    assert_eq!(other.len(), points.len());
    let mut followed = 0;
    for ((a, b), start) in usual.iter().zip(&other).zip(&points) {
        assert_eq!((a.len(), b.len()), (3, 3));
        for (a, b) in a.iter().zip(b) {
            assert!((a.score - b.score).abs() < 0.01, "{a:?} {b:?}");
            // The place of a point that is not seen means nothing.
            if a.score > 0.5 {
                let apart = (a.place[0] - b.place[0]).hypot(a.place[1] - b.place[1]);
                assert!(apart < 0.5, "{a:?} {b:?}");
            }
        }
        let moved = (a[2].place[0] - start[0] - 24.0).hypot(a[2].place[1] - start[1] - 10.0);
        followed += usize::from(a[2].score > 0.5 && moved < 3.0);
    }
    // Without this, two engines that see nothing would agree.
    assert!(followed > points.len() / 2, "{followed} points followed");
}
