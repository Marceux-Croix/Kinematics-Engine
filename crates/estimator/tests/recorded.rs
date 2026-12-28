//! Solves observations that a learning run saved, to study a hard case again
//! without its pictures. Name the files in the variable `SEEN`, with spaces between.

use estimator::{Observations, find_structure, fit};

#[test]
#[ignore = "needs saved observations"]
fn solve_saved_observations() {
    let files = std::env::var("SEEN").expect("SEEN names the files");
    for file in files.split_whitespace() {
        let text = std::fs::read_to_string(file).unwrap();
        let seen: Observations = serde_json::from_str(&text).unwrap();
        let begun = std::time::Instant::now();
        let fit = fit(&seen, &find_structure(&seen, 0.4), 0.4).unwrap();
        println!("{file}: {:.2} px, {:.1?}", fit.pixel_error, begun.elapsed());
        let kept = fit.points.iter().flatten().count();
        let on_arm = fit.structure.link_of_track.iter().flatten().count();
        println!(
            "  {kept} of {on_arm} points, parents {:?}",
            fit.structure.parent
        );
        let known: Vec<bool> = (0..fit.screws.len())
            .map(|m| fit.doubt(m).is_none())
            .collect();
        println!("  known {known:?}, apart {:.3?} rad", fit.disagreement);
    }
}
