//! Measures how often the planner finds a way between two places that are truly free, and whether
//! the way is truly free.

use super::{
    contact::{Positions, clearance},
    saved::Saved,
    touch::Touch,
};
use mechanism::Mechanism;
use motion::{ContactChecker, NoPath, Surroundings, find_path};
use std::thread;

/// Largest turn between two places of a way that are compared with the truth, in radians.
const LOOK: f64 = 0.05;

/// What the planner said about pairs of places.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Plans {
    pub asked: usize,
    pub found: usize,
    /// Pairs of which one place is refused or outside the ranges of the model.
    pub blocked: usize,
    /// Pairs with two allowed places and no way between them.
    pub no_way: usize,
    /// Ways on which parts truly touch.
    pub touching: usize,
}

impl Plans {
    /// Asks for a way between each two free places, on `threads` threads. The planner uses the
    /// `model`, a variant of the model in `saved` with the same joints.
    pub fn between(
        free: &Positions,
        saved: &Saved,
        model: &Mechanism,
        design: &Mechanism,
        touch: &Touch,
        threads: usize,
    ) -> Self {
        let places: Vec<_> = free.all.iter().filter(|(_, p)| p.is_empty()).collect();
        let places: Vec<_> = places.iter().map(|(at, _)| at).collect();
        let pairs: Vec<_> = places.as_chunks::<2>().0.iter().collect();
        let nothing = Surroundings::default();
        let checker = ContactChecker::new(model, &nothing, clearance(model));
        let to_model = |at: &[f64]| saved.to_learned(design, at);
        let ranges: Vec<[f64; 2]> = model.joints.iter().map(|j| j.range.value).collect();
        let truly_free = |way: &[Vec<f64>]| {
            way.windows(2).all(|ends| {
                let ends = [&ends[0], &ends[1]].map(|at| saved.learned_to_true(design, at));
                let [Some(from), Some(to)] = ends else {
                    return true;
                };
                let turns = from.iter().zip(&to).map(|(a, b)| (a - b).abs());
                let steps = (turns.fold(0.0, f64::max) / LOOK).ceil().max(1.0) as usize;
                (0..=steps).all(|step| {
                    let share = step as f64 / steps as f64;
                    let both = from.iter().zip(&to);
                    let at: Vec<f64> = both.map(|(a, b)| a + (b - a) * share).collect();
                    touch.pairs_at(&at).is_empty()
                })
            })
        };
        let ask = |pair: &&[&Vec<f64>; 2]| {
            let [from, to] = [0, 1].map(|side| to_model(pair[side]));
            let inside = |at: &[f64]| {
                let mut all = at.iter().zip(&ranges);
                all.all(|(at, [low, high])| (*low..=*high).contains(at))
            };
            if !inside(&from) || !inside(&to) {
                return Err(NoPath::GoalBlocked);
            }
            find_path(&checker, &ranges, &from, &to).map(|way| truly_free(&way))
        };
        let share = pairs.len().div_ceil(threads).max(1);
        let answers: Vec<_> = thread::scope(|scope| {
            let ask = &ask;
            let parts = pairs.chunks(share);
            let parts = parts.map(|part| scope.spawn(move || part.iter().map(ask).collect()));
            let parts: Vec<_> = parts.collect();
            let done = parts.into_iter().map(|part| part.join().expect("no panic"));
            done.flat_map(|answers: Vec<_>| answers).collect()
        });
        let count = |wanted: fn(&Result<bool, NoPath>) -> bool| {
            answers.iter().filter(|answer| wanted(answer)).count()
        };
        Self {
            asked: answers.len(),
            found: count(Result::is_ok),
            blocked: count(|a| matches!(a, Err(NoPath::StartBlocked | NoPath::GoalBlocked))),
            no_way: count(|a| matches!(a, Err(NoPath::NotFound))),
            touching: count(|a| matches!(a, Ok(false))),
        }
    }
}
