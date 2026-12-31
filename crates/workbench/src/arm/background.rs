//! Takes over the results of the work that runs beside the control loop: plans,
//! learning and the search for a bumped camera.

use super::*;

impl Arm {
    /// Takes over a finished plan: shows it as the ghost, and runs it unless it was only
    /// checked or the machine has moved since it was asked for.
    pub(super) fn follow_planner(&mut self) {
        let Some(plan) = self.planner.finished() else {
            return;
        };
        let Plan {
            purpose,
            start,
            result,
        } = plan;
        if purpose == Purpose::Correct {
            self.correct(result.ok().map(|(legs, _)| legs));
            return;
        }
        if purpose == Purpose::Steps
            && let Err(problem) = &result
        {
            self.no_way_for_check(&problem.reason);
            return;
        }
        let of_sequence = matches!(purpose, Purpose::Run | Purpose::Check);
        let (legs, preview) = match result {
            Ok(planned) => planned,
            Err(problem) => {
                if of_sequence {
                    self.desk.problem = Some((problem.step, problem.reason.clone()));
                    self.changed = true;
                    self.notice = Some(format!("{}.", capital(&problem.to_string())));
                } else {
                    self.notice = Some(format!("{}.", capital(&problem.reason)));
                }
                return;
            }
        };
        if of_sequence {
            self.desk.problem = None;
            self.changed = true;
        }
        let wait = match purpose {
            Purpose::Move | Purpose::Help | Purpose::Steps => {
                Duration::from_secs_f64(preview.seconds).min(LONGEST_PREVIEW)
            }
            Purpose::Run | Purpose::LookAgain | Purpose::Check | Purpose::Correct => Duration::ZERO,
        };
        if purpose != Purpose::Run {
            self.preview = Some(preview);
        }
        if purpose == Purpose::Check {
            self.notice = Some("Every step is possible.".into());
            return;
        }
        let Ok(present) = self.present() else { return };
        let model = self.knowledge.model.as_ref();
        let per_joint = model.map(|model| MotorDrives::of(model).per_joint());
        let mut pairs = present
            .iter()
            .zip(&start)
            .zip(per_joint.unwrap_or_default());
        let moved = pairs.any(|((a, b), per)| (a - b).abs() * per > SAME_POSE);
        if self.may_move().is_err() || moved {
            self.notice = Some("The machine moved meanwhile. Ask again.".into());
            return;
        }
        self.correction = None;
        self.mover.run(legs, wait, &present);
        self.running = Some(purpose);
    }

    /// Takes over the news of a running learning: progress, drafts, the model and its
    /// limits.
    pub(super) fn follow_learning(&mut self) {
        let Some((learning, _)) = &self.learning else {
            return;
        };
        let news: Vec<News> = learning.news.try_iter().collect();
        for item in news {
            match item {
                News::Progress(share) => {
                    if let Some((_, done)) = &mut self.learning {
                        *done = share;
                    }
                }
                News::Draft(model) => self.drafts.offer(*model),
                News::Learned(lesson) => {
                    self.drafts.clear();
                    self.recorder.model("estimator", &lesson.model);
                    let words = [lesson.remark, doubts(&lesson.model)].into_iter();
                    self.notice = words.flatten().reduce(|all, more| format!("{all} {more}"));
                    self.watch.learned(lesson.steady);
                    self.zero.learned(lesson.start_look);
                    self.knowledge = Knowledge {
                        learned: true,
                        boxes: vec![],
                        floor: lesson.floor,
                        reference: lesson.reference,
                        model: None,
                    };
                    self.helps
                        .learned(lesson.recording, lesson.fit, &lesson.full);
                    self.set_model(lesson.model);
                    self.bumped.clear();
                }
                News::Limits(model, floor) => {
                    self.recorder.model("limits", &model);
                    self.knowledge.floor = floor;
                    self.set_model(*model);
                }
                News::LookedAgain(data) => self.looked(data.0, data.1),
                News::Touched(result) => self.touched(*result),
                News::Weighing(told) => self.follow_weighing(*told),
                News::Remark(words) => self.notice = Some(words),
                News::Watched(motors) => self.recorder.looks(&motors),
                News::Picture(camera, frame) => self.recorder.picture(camera, &frame),
                News::Done => {
                    self.helps.touching = false;
                    self.drop_weighing();
                    self.drafts.clear();
                    self.learning = None;
                    // Such a job makes many moves, and some of them push.
                    self.zero.interval.hurry();
                }
                News::Failed(reason) => {
                    let what = match self.helps.looking.take() {
                        Some(_) => "The second look",
                        None => "Learning",
                    };
                    self.helps.touching = false;
                    self.drop_weighing();
                    self.drafts.clear();
                    self.notice = Some(format!("{what} ended early: {reason}."));
                    self.learning = None;
                }
            }
        }
    }

    /// Replaces the model and forgets the goals of the old one.
    pub(super) fn set_model(&mut self, model: Mechanism) {
        let count = model.joints.len();
        self.goals = vec![None; count];
        self.pulls = vec![None; count];
        self.knowledge.model = Some(model);
        // The report belongs to the model before.
        self.weighing.report = None;
        self.changed = true;
    }

    /// Notes cameras that were moved, and takes over their new places.
    pub(super) fn follow_cameras(&mut self) {
        let resting = self.mover.is_resting() && self.mode != Mode::Guiding;
        let idle = resting && self.learning.is_none() && !self.watch.is_looking();
        self.watch.watch(self.knowledge.learned && idle);
        while let Some(camera) = self.watch.news() {
            if !self.bumped.contains(&camera) && self.learning.is_none() {
                self.bumped.push(camera);
                let name = &self.views[camera].name;
                self.notice = Some(format!(
                    "The {name} camera was moved or covered. The machine model is still good."
                ));
            }
        }
        match self.watch.found() {
            None => {}
            Some(Ok(cameras)) => {
                let had_look = self.zero.can_look();
                if let Some(model) = &mut self.knowledge.model {
                    for (index, camera) in cameras {
                        model.cameras[index] = camera;
                        self.zero.forget_camera(index);
                    }
                }
                self.bumped.clear();
                self.changed = true;
                let mut words = "The camera's new place is known.".to_string();
                if had_look && !self.zero.can_look() {
                    words = format!("{words} {}", zero_state::words::NO_CAMERA);
                    self.zero.has_told = true;
                }
                self.notice = Some(words);
            }
            Some(Err(reason)) => self.notice = Some(capital(&reason)),
        }
    }
}

/// Names the joints that the program is not sure of, with the reason.
fn doubts(model: &Mechanism) -> Option<String> {
    let unsure = model.joints.iter().filter(|joint| !joint.axis.is_known());
    let words: Vec<String> = unsure
        .map(|joint| {
            let Learned { reason, .. } = &joint.axis;
            let reason = reason.as_deref().unwrap_or("no reason was given");
            format!("The program is not sure of {}: {reason}.", joint.name)
        })
        .collect();
    (!words.is_empty()).then(|| words.join(" "))
}

/// The same words with a capital first letter.
fn capital(words: &str) -> String {
    let mut letters = words.chars();
    let first = letters.next().into_iter().flat_map(char::to_uppercase);
    first.chain(letters).collect()
}
