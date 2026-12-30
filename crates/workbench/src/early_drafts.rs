//! Solves what the cameras saw so far while the learner still only watches, so that the window
//! shows the machine from its first joints on. Nothing but the display uses these answers.

use crate::draft_model::model_of;
use estimator::{Observations, find_structure, fit};
use learner::Draft;
use mechanism::{Mechanism, MotorAddress};
use std::{
    sync::mpsc::{self, Receiver, TryRecvError},
    thread,
    time::{Duration, Instant},
};

/// Makes drafts from the learner's observations, on a thread of its own.
pub struct EarlyDrafts {
    motors: Vec<MotorAddress>,
    /// Pixel error of the tracker.
    noise: f64,
    solving: Option<(Receiver<Mechanism>, Instant)>,
    /// The solver rests as long as it worked, so that the learning keeps most of the computer.
    rest: Option<(Instant, Duration)>,
}

impl EarlyDrafts {
    /// `motors` are the addresses of the motors that the observations list.
    pub fn new(motors: Vec<MotorAddress>, noise: f64) -> Self {
        Self {
            motors,
            noise,
            solving: None,
            rest: None,
        }
    }

    /// The model to show now, if there is a new one. The learner's own answer always counts
    /// more than one that is still being solved here.
    pub fn hear(&mut self, draft: &Draft) -> Option<Mechanism> {
        if let Some(fit) = draft.fit {
            self.solving = None;
            return Some(model_of(fit, draft.seen, draft.views, &self.motors));
        }
        let found = self.found();
        let rests = self.rest.is_some_and(|(from, time)| from.elapsed() < time);
        if self.solving.is_none() && !rests && has_moved(draft.seen) {
            self.solve(draft.seen.clone(), draft.views.to_vec());
        }
        found
    }

    /// The model from the solver thread, when it has finished.
    fn found(&mut self) -> Option<Mechanism> {
        let (answer, since) = self.solving.as_ref()?;
        let answer = answer.try_recv();
        if answer == Err(TryRecvError::Empty) {
            return None;
        }
        self.rest = Some((Instant::now(), since.elapsed()));
        self.solving = None;
        // Too little was seen for an answer when the thread ended without one.
        answer.ok()
    }

    /// Starts a thread that solves what was seen so far.
    fn solve(&mut self, seen: Observations, views: Vec<usize>) {
        let (tell, answer) = mpsc::channel();
        let (motors, noise) = (self.motors.clone(), self.noise);
        self.solving = Some((answer, Instant::now()));
        thread::spawn(move || {
            vision::step_back();
            if let Ok(fit) = fit(&seen, &find_structure(&seen, noise), noise) {
                let _ = tell.send(model_of(&fit, &seen, &views, &motors));
            }
        });
    }
}

/// Whether any point was seen at two poses.
fn has_moved(seen: &Observations) -> bool {
    let times = |track: &estimator::Track| track.pixels.iter().flatten().count();
    seen.tracks.iter().any(|track| times(track) > 1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use estimator::Track;
    use sim::{random_arm, see_points, surface_points, webcam};

    /// A three-joint arm that one camera saw exactly. Only the first `moved` joints turned.
    fn watched(moved: usize) -> Observations {
        let design = random_arm(3, 3);
        let size = [1280.0, 720.0];
        let eye = [0.9, -0.5, 0.6].into();
        let camera = webcam("test", eye, [0.0, 0.0, 0.25].into(), 60.0, [1280, 720]);
        let points = surface_points(&design, 30, 3);
        let mut poses = vec![vec![0.0; 3]];
        for joint in 0..moved {
            for turn in [-0.45, -0.3, -0.15, 0.15, 0.3, 0.45] {
                let mut pose = vec![0.0; 3];
                pose[joint] = turn;
                poses.push(pose);
            }
        }
        let see = |pose: &Vec<f64>| see_points(&design, &camera, size, pose, &points);
        let views: Vec<_> = poses.iter().map(see).collect();
        let track = |point: usize| Track::new(0, views.iter().map(|view| view[point]).collect());
        Observations {
            tracks: (0..points.len()).map(track).collect(),
            motors: poses,
            picture_sizes: vec![size],
        }
    }

    fn early() -> EarlyDrafts {
        let names = (0..3).map(|motor| MotorAddress(motor.to_string()));
        EarlyDrafts::new(names.collect(), 0.4)
    }

    /// Links with points on them, once the solver has an answer.
    fn shown_parts(early: &mut EarlyDrafts, seen: &Observations) -> usize {
        let draft = Draft {
            fit: None,
            seen,
            views: &[0],
        };
        // The solver has the lowest priority, so it can wait long on a busy computer. The limit
        // only ends a test that hangs.
        let since = Instant::now();
        while since.elapsed() < Duration::from_secs(600) {
            if let Some(model) = early.hear(&draft) {
                let has_points = |link: &&mechanism::Link| !link.points.is_empty();
                return model.links.iter().filter(has_points).count();
            }
            thread::sleep(Duration::from_millis(5));
        }
        panic!("no answer");
    }

    #[test]
    fn the_machine_grows_with_the_joints_that_moved() {
        let [one, all] = [1, 3].map(|moved| shown_parts(&mut early(), &watched(moved)));
        assert!(one >= 1 && one < all, "{one} {all}");
    }

    #[test]
    fn nothing_is_solved_before_a_move() {
        let mut early = early();
        let seen = watched(0);
        let draft = Draft {
            fit: None,
            seen: &seen,
            views: &[0],
        };
        assert!(early.hear(&draft).is_none() && early.solving.is_none());
    }
}
