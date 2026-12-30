//! Keeps a second camera from making the answer worse.
//!
//! What goes in: the answer from all cameras together, and the observations. What comes out: that
//! answer, or the one from a single camera when it leaves fewer joints in doubt. The cameras are
//! joined by the axes that each of them learned alone. A camera that sees the machine badly can
//! learn wrong axes, and the joined answer is then wrong too, although the other camera alone
//! was right.

use crate::{Fit, Observations, cameras::with_first, init::only_camera, parallel::side_by_side};

/// Returns the answer with the most known joints: `together`, or the answer of one camera.
/// `alone` solves data in which only camera 0 sees points, and gets the number that this camera
/// has in `seen`. Without a doubt in `together`, or with one camera, nothing is solved.
pub(crate) fn with_best_view<E: Send>(
    together: Result<Fit, E>,
    seen: &Observations,
    alone: impl Fn(&Observations, usize) -> Option<Fit> + Sync,
) -> Result<Fit, E> {
    let is_clear = together
        .as_ref()
        .is_ok_and(|fit| known(fit) == fit.solved.len());
    let cameras: Vec<usize> = (0..seen.picture_sizes.len()).collect();
    if is_clear || cameras.len() < 2 {
        return together;
    }
    let from_one = |&camera: &usize| alone(&only_camera(&with_first(seen, camera), 0), camera);
    let answers = side_by_side(&cameras, from_one);
    let best = answers
        .into_iter()
        .flatten()
        // The first of equal cameras.
        .rev()
        .max_by_key(known);
    let limit = together.as_ref().map_or(0, known);
    match best {
        Some(best) if known(&best) > limit => Ok(best),
        _ => together,
    }
}

/// Returns how many joints of an answer are known.
fn known(fit: &Fit) -> usize {
    let joints = 0..fit.solved.len();
    joints.filter(|&joint| fit.doubt(joint).is_none()).count()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Structure, Track, init::blank_fit};
    use mechanism::JointKind;

    fn seen(cameras: usize) -> Observations {
        Observations {
            picture_sizes: vec![[1280.0, 720.0]; cameras],
            motors: vec![vec![0.0; 3]; 2],
            tracks: (0..cameras)
                .map(|camera| Track::new(camera, vec![Some([600.0, 300.0]); 2]))
                .collect(),
        }
    }

    /// An answer in which only the last joints are in doubt. `lens` marks where it comes from.
    fn answer(known: usize, lens: f64) -> Fit {
        let structure = Structure {
            parent: vec![None; 3],
            kinds: vec![JointKind::Rotating; 3],
            drives: (0..3).map(|motor| vec![(motor, 1.0)]).collect(),
            notes: vec![None; 3],
            link_of_track: vec![None; 1],
        };
        let mut fit = blank_fit(&seen(1), &structure, lens, false, 0.4);
        fit.pixel_error = 0.3;
        fit.disagreement = vec![0.0; 3];
        fit.solved[known..].fill(false);
        assert_eq!(super::known(&fit), known);
        fit
    }

    const TOGETHER: f64 = 0.8;

    /// The lens of the answer that is chosen, when the cameras alone know these many joints.
    fn chosen(together: Result<Fit, ()>, alone: [Option<usize>; 2]) -> Result<f64, ()> {
        let solve = |_: &Observations, camera: usize| {
            let lens = 0.9 + 0.1 * camera as f64;
            alone[camera].map(|known| answer(known, lens))
        };
        let fit = with_best_view(together, &seen(2), solve)?;
        Ok((fit.lenses[0].focal / 128.0).round() / 10.0)
    }

    #[test]
    fn a_camera_that_knows_more_alone_wins() {
        assert_eq!(chosen(Ok(answer(1, TOGETHER)), [Some(2), Some(1)]), Ok(0.9));
        assert_eq!(chosen(Ok(answer(1, TOGETHER)), [None, Some(3)]), Ok(1.0));
        assert_eq!(chosen(Err(()), [Some(2), Some(2)]), Ok(0.9));
    }

    #[test]
    fn all_cameras_together_win_when_they_know_as_much() {
        assert_eq!(
            chosen(Ok(answer(2, TOGETHER)), [Some(2), None]),
            Ok(TOGETHER)
        );
        assert_eq!(chosen(Err(()), [Some(0), None]), Err(()));
    }

    #[test]
    fn nothing_is_solved_again_without_a_doubt() {
        let never = |_: &Observations, _: usize| panic!("not needed");
        let clear = with_best_view(Ok::<_, ()>(answer(3, TOGETHER)), &seen(2), never);
        assert!(clear.is_ok());
        let one = with_best_view(Ok::<_, ()>(answer(1, TOGETHER)), &seen(1), never);
        assert!(one.is_ok());
    }

    #[test]
    fn a_camera_alone_gets_only_its_own_points() {
        let solve = |seen: &Observations, _: usize| {
            let counts = [0, 1].map(|camera| {
                let own = seen.tracks.iter().filter(|track| track.camera == camera);
                own.flat_map(|track| &track.pixels).flatten().count()
            });
            assert_eq!(counts, [2, 0]);
            None
        };
        assert!(with_best_view(Err(()), &seen(2), solve).is_err());
    }
}
