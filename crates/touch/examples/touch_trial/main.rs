//! Lets learned machines touch a simulated table, and measures what the contacts change.
//!
//! `cargo run --release -p touch --example touch_trial -- so101 6 16 12`
//!
//! The numbers are the machines, the contacts, and the pictures in chosen positions that the machine
//! learned from before.

#[path = "../shared/bench.rs"]
mod bench;
#[path = "../../../estimator/tests/common/mod.rs"]
mod common;
#[path = "../shared/contact_error.rs"]
mod contact_error;
#[path = "../shared/lesson.rs"]
mod lesson;
#[path = "../shared/more_pictures.rs"]
mod more_pictures;

use common::{axis_errors, median, outside::tip_error};
use contact_error::measure;
use estimator::{Fit, OutsideEvidence, TouchedSurface, Verdict, refine, refine_with};
use lesson::{Lesson, NOISE};
use more_pictures::{Way, with_more};
use sim::{Gears, HardTable, Readings};
use touch::Allowance;

/// The mean error of all axes but the last in degrees, that of the last one, and the error of the
/// tip in millimeters.
type Errors = [f64; 3];

/// What one machine gave.
struct Trial {
    before: Errors,
    after: Errors,
    /// With the same contacts, but without any contact error.
    exact: Errors,
    /// Usual contact error in millimeters, largest force in newtons, minutes and contacts.
    contacts: [f64; 4],
    /// Whether the estimator used the contacts.
    used: bool,
}

fn main() {
    let mut args = std::env::args().skip(1);
    let name = args.next().unwrap_or("so101".into());
    let mut number = |usual: usize| {
        args.next()
            .map_or(usual, |text| text.parse().expect("a number"))
    };
    let (count, contacts, pictures) = (number(6), number(16), number(0));
    let gears = match name.as_str() {
        "so101" => Gears::hobby(),
        _ => Gears::industrial(),
    };
    let mut all = vec![];
    for mut lesson in (0..count as u64).filter_map(|seed| Lesson::new(&name, seed)) {
        if pictures > 0 {
            lesson.case.seen = with_more(&lesson, Way::Best, pictures);
            lesson.fit = refine(&lesson.fit, &lesson.case.seen, NOISE);
        }
        all.extend(trial(&lesson, gears, contacts));
    }
    if all.is_empty() {
        return println!("{name}: no machine touched the table");
    }
    let used = all.iter().filter(|one| one.used).count();
    println!(
        "{name}, {pictures} more pictures: medians over {} machines, contacts used for {used}",
        all.len()
    );
    let middle = |what: &dyn Fn(&Trial) -> f64| median(all.iter().map(what).collect());
    let titles = ["axes but the last, deg", "last axis, deg", "tip, mm"];
    for (index, title) in titles.iter().enumerate() {
        println!(
            "  {title:24} before {:.2}, after {:.2}, with exact contacts {:.2}",
            middle(&|one| one.before[index]),
            middle(&|one| one.after[index]),
            middle(&|one| one.exact[index])
        );
    }
    let titles = [
        "contact error, mm",
        "largest force, N",
        "minutes",
        "contacts",
    ];
    for (index, title) in titles.iter().enumerate() {
        println!("  {title:24} {:.2}", middle(&|one| one.contacts[index]));
    }
}

fn errors(lesson: &Lesson, fit: &Fit) -> Errors {
    let axes = axis_errors(&lesson.case, fit);
    let (last, others) = axes.split_last().expect("there are axes");
    let mean = others.iter().sum::<f64>() / others.len() as f64;
    [mean, *last, tip_error(&lesson.case, lesson.seed, fit)]
}

/// Learns the machine again with the contacts, and says whether they were used.
fn refined(lesson: &Lesson, surface: TouchedSurface) -> (Fit, bool) {
    let evidence = OutsideEvidence {
        surfaces: vec![surface],
        ..Default::default()
    };
    let after = refine_with(&lesson.fit, &lesson.case.seen, NOISE, &evidence);
    let verdict = &after.verdicts.surfaces[0];
    println!("  {verdict:?}");
    (after.fit, matches!(verdict, Verdict::Fits { .. }))
}

fn trial(lesson: &Lesson, gears: Gears, contacts: usize) -> Option<Trial> {
    let model = bench::learned_model(lesson);
    let allowance = Allowance {
        surroundings_clear: true,
        speed: 0.5,
        torque: 0.8,
        contacts,
    };
    let table = HardTable::desk();
    let ran = bench::touch_table(
        lesson,
        &model,
        gears,
        table,
        Readings::cheap_load(),
        allowance,
    );
    let minutes = ran.time.as_secs_f64() / 60.0;
    println!(
        "machine {}: {minutes:.1} minutes, {:.1} N",
        lesson.seed, ran.force
    );
    let report = match ran.report {
        Ok(report) => report,
        Err(error) => {
            println!("  nothing moved: {error}");
            return None;
        }
    };
    let made = report.contacts.len();
    println!(
        "  {made} contacts, failed {:?}, ended {:?}",
        report.failed, report.ended
    );
    let mut links: Vec<_> = ran.spots.iter().map(|one| one.link.0).collect();
    links.dedup();
    println!("  parts that touched: {links:?}");
    let touches: Vec<_> = report
        .contacts
        .iter()
        .map(|one| one.motors.clone())
        .collect();
    let measured = measure(&lesson.case.design.mechanism, &touches);
    // Six numbers are fitted to the contacts.
    let free = made.saturating_sub(6).max(1) as f64;
    let squares: f64 = measured.misses.iter().map(|miss| miss * miss).sum();
    let (after, used) = refined(lesson, report.surface(1.0));
    // The same contacts without any error show whether the contact error limits the gain.
    let (exact, _) = refined(
        lesson,
        TouchedSurface {
            touches: measured.exact,
            ..report.surface(1.0)
        },
    );
    let trial = Trial {
        before: errors(lesson, &lesson.fit),
        after: errors(lesson, &after),
        exact: errors(lesson, &exact),
        contacts: [
            1000.0 * (squares / free).sqrt(),
            ran.force,
            minutes,
            made as f64,
        ],
        used,
    };
    println!(
        "  before {:.2?}, after {:.2?}, exact {:.2?}",
        trial.before, trial.after, trial.exact
    );
    for (when, fit) in [("before", &lesson.fit), ("after", &after)] {
        let axes = axis_errors(&lesson.case, fit);
        let doubts: Vec<usize> = (0..axes.len())
            .filter(|&j| fit.doubt(j).is_some())
            .collect();
        println!("  {when}: axes {axes:.1?}, in doubt {doubts:?}");
    }
    Some(trial)
}
