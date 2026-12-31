//! Measures how long an explorer thinks, apart from the time for pictures and points.

use estimator::{Fit, Observations};
use learner::Explorer;
use std::{
    fs,
    path::PathBuf,
    time::{Duration, Instant},
};

pub struct Timed<E> {
    pub explorer: E,
    /// Where the points go before each long thought, so that a trial that is stopped can go
    /// on from there.
    pub notes: Option<PathBuf>,
    pub spent: Duration,
}

impl<E: Explorer> Timed<E> {
    fn clocked<R>(&mut self, name: &str, seen: &Observations, ask: impl FnOnce(&mut E) -> R) -> R {
        if let Some(file) = &self.notes {
            let text = serde_json::to_string(seen).expect("plain numbers");
            fs::write(file, text).expect("the folder of `SEEN` can be written");
        }
        let begun = Instant::now();
        let answer = ask(&mut self.explorer);
        let took = begun.elapsed();
        self.spent += took;
        if took.as_secs() >= 1 {
            let poses = seen.motors.len();
            eprintln!("{name} with {poses} poses took {:.1} s", took.as_secs_f64());
        }
        answer
    }
}

impl<E: Explorer> Explorer for Timed<E> {
    fn next(&mut self, seen: &Observations, reach: f64) -> Option<Vec<f64>> {
        self.clocked("next", seen, |explorer| explorer.next(seen, reach))
    }

    fn farther(&mut self, seen: &Observations, widest: f64) -> Option<Vec<f64>> {
        self.clocked("farther", seen, |explorer| explorer.farther(seen, widest))
    }

    fn planned(&mut self) -> Option<Vec<f64>> {
        self.explorer.planned()
    }

    // The learning routine also corrects the followed places with the answer.
    fn answer(&mut self) -> Option<Fit> {
        self.explorer.answer()
    }
}
