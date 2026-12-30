//! Measures whether positions that keep a spot of the tip at one pixel improve the axes more
//! than the same number of positions that the program chooses anyway (`best_for_motor`).
//!
//! `cargo run --release -p touch --example same_pixel -- so101 12`

#[path = "../../../estimator/tests/common/mod.rs"]
mod common;
#[path = "../shared/lesson.rs"]
mod lesson;
#[path = "../shared/more_pictures.rs"]
mod more_pictures;

use common::{axis_errors, median, outside::tip_error};
use estimator::{Fit, refine};
use lesson::{Lesson, NOISE};
use more_pictures::{Way, with_more};

/// Positions that each way may add.
const ADDED: usize = 12;
const WAYS: [(&str, Way); 4] = [
    ("random", Way::Random),
    ("best_for_motor", Way::Best),
    ("same pixel", Way::SamePixel),
    ("same pixel, best_for_motor", Way::BestSamePixel),
];

fn main() {
    let mut args = std::env::args().skip(1);
    let name = args.next().unwrap_or("so101".into());
    let count: u64 = args
        .next()
        .map_or(12, |text| text.parse().expect("a number"));
    let lessons: Vec<_> = (0..count)
        .filter_map(|seed| Lesson::new(&name, seed))
        .collect();
    println!("{name}: {} of {count} machines learned", lessons.len());
    let show = |label: &str, errors: Vec<[f64; 2]>| {
        let of = |what: usize| median(errors.iter().map(|error| error[what]).collect());
        println!("{label:28} axes {:.2} deg, tip {:.1} mm", of(0), of(1));
    };
    let start = |lesson: &Lesson| errors(lesson, &refine(&lesson.fit, &lesson.case.seen, NOISE));
    show("before", lessons.iter().map(start).collect());
    for (label, way) in WAYS {
        show(
            label,
            lessons.iter().map(|lesson| after(lesson, way)).collect(),
        );
    }
}

/// The mean error of all axes in degrees, and the error of the tip in millimeters.
fn errors(lesson: &Lesson, fit: &Fit) -> [f64; 2] {
    let axes = axis_errors(&lesson.case, fit);
    let mean = axes.iter().sum::<f64>() / axes.len() as f64;
    [mean, tip_error(&lesson.case, lesson.seed, fit)]
}

fn after(lesson: &Lesson, way: Way) -> [f64; 2] {
    errors(
        lesson,
        &refine(&lesson.fit, &with_more(lesson, way, ADDED), NOISE),
    )
}
