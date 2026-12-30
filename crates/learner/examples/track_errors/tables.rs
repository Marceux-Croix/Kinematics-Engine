//! Tables of the errors of the followed points.

use crate::{sightings::Sighting, thinning::clear_tracks};
use nalgebra::Vector2;

/// Larger errors are lost points. The averages leave them out, and a column counts them.
const LOST: f64 = 5.0;

/// Prints the errors by link, by slant of the surface, by nearness to an edge and by turn.
pub fn print(sightings: &[Sighting]) {
    println!(
        "{:<26} {:>6} {:>7} {:>7} {:>6} {:>6} {:>6} {:>6} {:>7} {:>6}",
        "errors in pixels",
        "count",
        "mean x",
        "mean y",
        "middle",
        "track",
        "rest",
        "lag %",
        "lost %",
        "hid %"
    );
    let rows = |title: &str, group: &dyn Fn(&Sighting) -> Option<usize>, names: &[&str]| {
        for (index, name) in names.iter().enumerate() {
            let own: Vec<_> = sightings
                .iter()
                .filter(|s| group(s) == Some(index))
                .collect();
            print_row(&format!("{title} {name}"), &own);
        }
    };
    let clear = clear_tracks(sightings);
    for link in 0..=6 {
        let own = sightings.chunk_by(|a, b| a.track == b.track);
        let own: Vec<_> = own.filter(|own| own[0].link == link).collect();
        let sharp = own.iter().filter(|own| clear.contains(&own[0].track));
        println!("link {link}: {} tracks, {} clear", own.len(), sharp.count());
    }
    print_row("all", &sightings.iter().collect::<Vec<_>>());
    rows(
        "exactness",
        &|s| Some(usize::from(s.blur > 1.0)),
        &["sharp", "rough"],
    );
    for (kind, rough) in [("sharp", false), ("rough", true)] {
        let of_kind = |s: &Sighting| (s.blur > 1.0) == rough;
        let title = |what: &str| format!("{kind} {what}");
        rows(
            &title("link"),
            &|s| of_kind(s).then_some(s.link),
            &["0", "1", "2", "3", "4", "5", "6"],
        );
        rows(
            &title("slant at start"),
            &|s| of_kind(s).then(|| bin(s.slant[0], &[30.0, 50.0, 70.0])),
            &["0-30", "30-50", "50-70", "70-90"],
        );
        rows(
            &title("slant change"),
            &|s| of_kind(s).then(|| bin((s.slant[1] - s.slant[0]).abs(), &[5.0, 15.0, 30.0])),
            &["0-5", "5-15", "15-30", "30+"],
        );
        rows(
            &title("edge"),
            &|s| of_kind(s).then(|| bin(s.edge, &[4.0, 7.0, 13.0, 25.0])),
            &["0-3", "6", "9-12", "15-24", "far"],
        );
        rows(
            &title("turn"),
            &|s| of_kind(s).then(|| bin(s.turned, &[1.0, 10.0, 25.0, 45.0])),
            &["0", "1-10", "10-25", "25-45", "45+"],
        );
        rows(
            &title("motion"),
            &|s| of_kind(s).then(|| bin(s.moved.norm(), &[2.0, 20.0, 50.0, 100.0, 200.0])),
            &["0-2", "2-20", "20-50", "50-100", "100-200", "200+"],
        );
    }
}

/// The number of limits that a value reaches.
fn bin(value: f64, limits: &[f64]) -> usize {
    limits.iter().filter(|limit| value >= **limit).count()
}

/// One row: the number of pixels, their mean error, the middle size of the errors, the
/// spread between tracks and inside them, the share of the motion that the followed point
/// stays behind, and the shares of lost and of hidden points.
fn print_row(name: &str, own: &[&Sighting]) {
    if own.is_empty() {
        return;
    }
    let count = own.len() as f64;
    let mut sizes: Vec<f64> = own.iter().map(|s| s.error.norm()).collect();
    sizes.sort_by(f64::total_cmp);
    let kept: Vec<_> = own.iter().filter(|s| s.error.norm() < LOST).collect();
    let mean =
        |errors: &[Vector2<f64>]| errors.iter().sum::<Vector2<f64>>() / errors.len().max(1) as f64;
    let whole = mean(&kept.iter().map(|s| s.error).collect::<Vec<_>>());
    let (mut between, mut inside) = (0.0, 0.0);
    // The sightings of a track follow each other.
    for track in kept.chunk_by(|a, b| a.track == b.track) {
        let errors: Vec<_> = track.iter().map(|s| s.error).collect();
        let middle = mean(&errors);
        between += middle.norm_squared() * errors.len() as f64;
        inside += errors
            .iter()
            .map(|e| (e - middle).norm_squared())
            .sum::<f64>();
    }
    let along: f64 = kept.iter().map(|s| s.error.dot(&s.moved)).sum();
    let motion: f64 = kept.iter().map(|s| s.moved.norm_squared()).sum();
    let hidden = own.iter().filter(|s| s.hidden).count() as f64;
    let spread = |sum: f64| (sum / kept.len().max(1) as f64).sqrt();
    println!(
        "{name:<26} {:>6} {:>7.3} {:>7.3} {:>6.2} {:>6.2} {:>6.2} {:>6.2} {:>7.1} {:>6.1}",
        own.len(),
        whole.x,
        whole.y,
        sizes[sizes.len() / 2],
        spread(between),
        spread(inside),
        -100.0 * along / motion.max(1e-9),
        100.0 * (count - kept.len() as f64) / count,
        100.0 * hidden / count,
    );
}
