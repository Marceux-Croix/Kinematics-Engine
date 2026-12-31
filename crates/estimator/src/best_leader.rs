//! Keeps the choice of the first camera from deciding the answer.
//!
//! What goes in: a way to calculate the machine from all cameras, starting from any one of them.
//! What comes out: the answer that explains the pictures best. The search starts from the answer of
//! one camera alone. When that camera sees some parts badly, its lens and its axes can be so wrong
//! that no small step leads from them to the right answer, although another camera would lead
//! there.

use crate::{Fit, parallel::side_by_side};

/// The first, quick solution from all cameras together, with one of them as the leader.
pub(crate) trait Lead: Sync + Send {
    type Error: Send;

    /// Its error in the pictures. Infinite when there is no solution.
    fn cost(&self) -> f64;

    /// Whether the error is so small that no other leader is needed.
    fn is_promising(&self) -> bool;

    /// Whether its lenses can be those of webcams.
    fn is_plausible(&self) -> bool;

    /// The finished answer. This takes the most time, above all when the start is wrong.
    fn finish(&self) -> Result<Fit, Self::Error>;
}

/// Returns the finished answer from the camera that leads best. `quick` makes the first solution
/// with a camera as the leader, and `cost` gives the error of a finished answer.
///
/// Camera `usual` leads when its first solution is promising. Otherwise the promising one of the
/// `cameras` with the lowest error leads. When none is promising, their first errors tell nothing, so
/// all with plausible lenses are finished, and the lowest error of the finished answers decides.
///
/// When the answer of a promising `usual` leaves a joint in doubt, another camera can still win. It is
/// finished only when its first solution is already better.
pub(crate) fn with_best_leader<L: Lead>(
    cameras: usize,
    usual: usize,
    quick: impl Fn(usize) -> L + Sync,
    cost: impl Fn(&Fit) -> f64,
) -> Result<Fit, L::Error> {
    let others = || -> Vec<L> {
        let others: Vec<usize> = (0..cameras).filter(|&camera| camera != usual).collect();
        side_by_side(&others, |&camera| quick(camera))
    };
    let first = quick(usual);
    if !first.is_promising() {
        // The usual leader comes first, so it wins when the errors are equal.
        let all: Vec<L> = std::iter::once(first).chain(others()).collect();
        let promising = all.iter().filter(|start| start.is_promising());
        if let Some(best) = promising.min_by(|a, b| a.cost().total_cmp(&b.cost())) {
            return best.finish();
        }
        let plausible: Vec<&L> = all.iter().filter(|start| start.is_plausible()).collect();
        // An impossible lens hardly ever leads to an answer, and the search from it takes long.
        let chosen = match plausible.is_empty() {
            true => all.iter().collect(),
            false => plausible,
        };
        let answers = side_by_side(&chosen, |start| start.finish());
        let error = |answer: &Result<Fit, L::Error>| answer.as_ref().map_or(f64::INFINITY, &cost);
        let answers = answers.into_iter().map(|answer| (error(&answer), answer));
        let best = answers.min_by(|a, b| a.0.total_cmp(&b.0));
        return best.expect("at least the usual leader").1;
    }
    let answer = first.finish();
    let is_clear = |fit: &Fit| (0..fit.solved.len()).all(|joint| fit.doubt(joint).is_none());
    if answer.as_ref().is_ok_and(is_clear) {
        return answer;
    }
    let limit = answer.as_ref().map_or(f64::INFINITY, &cost);
    let better = others()
        .into_iter()
        .filter(|start| start.cost() < limit)
        .min_by(|a, b| a.cost().total_cmp(&b.cost()));
    match better.map(|start| start.finish()) {
        Some(Ok(other)) if cost(&other) < limit => Ok(other),
        _ => answer,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Observations, Structure, Track, init::blank_fit};
    use mechanism::JointKind;
    use std::sync::Mutex;

    /// An answer in which one of two joints can be in doubt. `lens` marks where it comes from.
    fn answer(is_clear: bool, lens: f64) -> Fit {
        let seen = Observations {
            picture_sizes: vec![[1280.0, 720.0]],
            motors: vec![vec![0.0; 2]; 2],
            tracks: vec![Track::new(0, vec![Some([600.0, 300.0]); 2])],
        };
        let structure = Structure {
            parent: vec![None; 2],
            kinds: vec![JointKind::Rotating; 2],
            drives: (0..2).map(|motor| vec![(motor, 1.0)]).collect(),
            notes: vec![None; 2],
            link_of_track: vec![None; 1],
        };
        let mut fit = blank_fit(&seen, &structure, lens, false, 0.4);
        fit.pixel_error = 0.3;
        fit.disagreement = vec![0.0; 2];
        fit.solved[1] = is_clear;
        fit
    }

    /// A first solution of the tests with a larger error than this has an impossible lens.
    const ODD_LENS: f64 = 1000.0;

    /// A first solution of the tests.
    #[derive(Clone, Copy)]
    struct Start {
        camera: usize,
        /// `None` when it leads nowhere.
        error: Option<f64>,
        /// Whether no joint of its finished answer is in doubt.
        is_clear: bool,
        has_odd_lens: bool,
    }

    impl Lead for (Start, &Mutex<Vec<usize>>) {
        type Error = ();
        fn cost(&self) -> f64 {
            self.0.error.unwrap_or(f64::INFINITY)
        }
        fn is_promising(&self) -> bool {
            self.cost() <= 10.0
        }
        fn is_plausible(&self) -> bool {
            !self.0.has_odd_lens
        }
        fn finish(&self) -> Result<Fit, ()> {
            self.1.lock().unwrap().push(self.0.camera);
            self.0.error.ok_or(())?;
            Ok(answer(self.0.is_clear, 0.5 + self.0.camera as f64))
        }
    }

    /// The leader of the chosen answer among three cameras, and which ones were finished, by
    /// number. Camera 1 is the usual one. For each camera: its error, and whether it is clear.
    fn chosen(starts: [(Option<f64>, bool); 3]) -> (Result<usize, ()>, Vec<usize>) {
        let errors = starts.map(|(error, _)| error.unwrap_or(f64::NAN));
        chosen_by(starts, errors)
    }

    /// The same when the finished answers have these errors instead of those of the first solutions.
    fn chosen_by(
        starts: [(Option<f64>, bool); 3],
        errors: [f64; 3],
    ) -> (Result<usize, ()>, Vec<usize>) {
        let finished = Mutex::new(vec![]);
        let camera_of = |fit: &Fit| (fit.lenses[0].focal / 1280.0) as usize;
        let quick = |camera: usize| {
            let (error, is_clear) = starts[camera];
            let start = Start {
                camera,
                error,
                is_clear,
                has_odd_lens: error.is_some_and(|error| error > ODD_LENS),
            };
            (start, &finished)
        };
        let cost = |fit: &Fit| errors[camera_of(fit)];
        let best = with_best_leader(3, 1, quick, cost).map(|fit| camera_of(&fit));
        let mut finished = finished.into_inner().unwrap();
        // Side by side, the order is chance.
        finished.sort_unstable();
        (best, finished)
    }

    #[test]
    fn a_promising_start_with_a_clear_answer_needs_no_other_leader() {
        let better = (Some(1.0), true);
        assert_eq!(
            chosen([better, (Some(5.0), true), better]),
            (Ok(1), vec![1])
        );
    }

    #[test]
    fn a_bad_start_is_never_finished_when_another_one_is_better() {
        let starts = [(Some(30.0), true), (Some(40.0), true), (Some(6.0), false)];
        assert_eq!(chosen(starts), (Ok(2), vec![2]));
    }

    #[test]
    fn among_bad_starts_the_finished_answers_decide() {
        let starts = [30.0, 40.0, 35.0].map(|error| (Some(error), true));
        let all = vec![0, 1, 2];
        assert_eq!(chosen_by(starts, [28.0, 5.0, 30.0]), (Ok(1), all.clone()));
        assert_eq!(chosen_by(starts, [7.0; 3]), (Ok(1), all));
    }

    #[test]
    fn an_impossible_lens_counts_only_when_there_is_no_other() {
        let starts = [2000.0, 3000.0, 35.0].map(|error| (Some(error), true));
        assert_eq!(chosen_by(starts, [1.0, 2.0, 9.0]), (Ok(2), vec![2]));
        let starts = [2000.0, 3000.0, 4000.0].map(|error| (Some(error), true));
        assert_eq!(chosen_by(starts, [3.0, 2.0, 1.0]).0, Ok(2));
    }

    #[test]
    fn a_doubted_answer_gives_way_only_to_a_better_one() {
        let doubted = (Some(5.0), false);
        let starts = [(Some(6.0), true), doubted, (Some(4.0), false)];
        assert_eq!(chosen(starts), (Ok(2), vec![1, 2]));
        let worse = (Some(6.0), true);
        assert_eq!(chosen([worse, doubted, worse]), (Ok(1), vec![1]));
    }

    #[test]
    fn another_leader_helps_when_the_usual_one_leads_nowhere() {
        let nowhere = (None, false);
        assert_eq!(chosen([(Some(90.0), true), nowhere, nowhere]).0, Ok(0));
        assert_eq!(chosen([nowhere; 3]).0, Err(()));
    }
}
