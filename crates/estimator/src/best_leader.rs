//! Keeps the choice of the first camera from deciding the answer.
//!
//! What goes in: a way to calculate the machine from all cameras, starting from any one of them.
//! What comes out: the answer that explains the pictures best. The search starts from the answer of
//! one camera alone. When that camera sees some parts badly, its lens and its axes can be so wrong
//! that no small step leads from them to the right answer, although another camera would lead
//! there.

use crate::{Fit, parallel::side_by_side};

/// Returns the answer that starts from camera `usual`. When there is none, or when it leaves a joint
/// in doubt, each other of the `cameras` leads once too, and the answer with the lowest `cost` is
/// kept.
pub(crate) fn with_best_leader<E: Send>(
    cameras: usize,
    usual: usize,
    from: impl Fn(usize) -> Result<Fit, E> + Sync,
    cost: impl Fn(&Fit) -> f64,
) -> Result<Fit, E> {
    let first = from(usual);
    let is_clear = |fit: &Fit| (0..fit.solved.len()).all(|joint| fit.doubt(joint).is_none());
    if first.as_ref().is_ok_and(is_clear) {
        return first;
    }
    let others: Vec<usize> = (0..cameras).filter(|&camera| camera != usual).collect();
    let answers = side_by_side(&others, |&camera| from(camera).ok());
    let answers = answers.into_iter().flatten().map(|fit| (cost(&fit), fit));
    let best = answers.min_by(|a, b| a.0.total_cmp(&b.0));
    match (first, best) {
        (Ok(first), Some((other, _))) if cost(&first) <= other => Ok(first),
        (_, Some((_, best))) => Ok(best),
        (first, None) => first,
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

    /// Which of three cameras led the chosen answer, and which ones were asked. Camera 1 is the
    /// usual one. For each camera: whether its answer is clear, and its error.
    fn chosen(answers: [Option<(bool, f64)>; 3]) -> (Result<usize, ()>, Vec<usize>) {
        let asked = Mutex::new(vec![]);
        let lens = |camera: usize| 0.5 + camera as f64;
        let camera_of = |fit: &Fit| (fit.lenses[0].focal / 1280.0) as usize;
        let from = |camera: usize| {
            asked.lock().unwrap().push(camera);
            let (is_clear, _) = answers[camera].ok_or(())?;
            Ok(answer(is_clear, lens(camera)))
        };
        let cost = |fit: &Fit| answers[camera_of(fit)].unwrap().1;
        let best = with_best_leader(3, 1, from, cost).map(|fit| camera_of(&fit));
        let mut asked = asked.into_inner().unwrap();
        asked.sort_unstable();
        (best, asked)
    }

    #[test]
    fn a_clear_answer_needs_no_other_leader() {
        let better = Some((true, 1.0));
        assert_eq!(
            chosen([better, Some((true, 5.0)), better]),
            (Ok(1), vec![1])
        );
    }

    #[test]
    fn the_leader_with_the_lowest_error_wins_when_joints_are_in_doubt() {
        let doubted = |error| Some((false, error));
        let all = vec![0, 1, 2];
        assert_eq!(
            chosen([doubted(4.0), doubted(5.0), doubted(3.0)]),
            (Ok(2), all.clone())
        );
        assert_eq!(
            chosen([doubted(6.0), doubted(5.0), None]),
            (Ok(1), all.clone())
        );
        assert_eq!(chosen([doubted(5.0), doubted(5.0), None]), (Ok(1), all));
    }

    #[test]
    fn another_leader_helps_when_the_usual_one_leads_nowhere() {
        assert_eq!(chosen([Some((false, 9.0)), None, None]).0, Ok(0));
        assert_eq!(chosen([None; 3]).0, Err(()));
    }
}
