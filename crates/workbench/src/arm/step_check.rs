//! Looks for lost steps while the machine is driven. Now and then it goes to the start position,
//! looks, corrects the counts that are wrong, and goes back to where it was.
//!
//! ```text
//! Announced -> Going -> Settling -> Looking -> Returning -> end
//!                ^                     |
//!                +-- a count corrected +--> end, with the counts not trusted
//! ```
//!
//! Only a machine with a motor that counts its steps does this. It counts each move, also those of
//! the tip: the look at the tip corrects one lost group of steps like any small error, and does not
//! tell that the counts are wrong. Any command that moves the machine ends the check, and so does
//! Stop.

use super::{helps::AT_START, *};
use crate::{
    uncounted,
    zero::{Trust, words},
};
use learner::{Counted, Finding, Found};
use std::sync::mpsc;

/// The machine rests this long before it says that it wants to check, and as long again before it
/// goes. A person who is about to do the next move is then not disturbed.
pub(super) const PAUSE: Duration = Duration::from_secs(5);
/// The machine stands this long before a look, so that nothing swings.
const SETTLE: Duration = Duration::from_millis(400);
/// Time before another look when the points were not found. A person may walk through the picture.
const LOOK_AGAIN: Duration = Duration::from_secs(1);
/// Looks that may find too few points.
const LOOKS: usize = 3;
/// Corrections of the counts in one check. Each look tells an angle better the nearer it is, and
/// one that is still wrong after these has another cause.
const ROUNDS: usize = 4;
/// Farther than this (radians) from its count, a motor is not corrected. The calculation holds for
/// small turns, and the way back would begin at a wrong place.
const FARTHEST: f64 = 0.4;

/// A check that runs.
pub(super) struct Check {
    stage: Stage,
    /// Where the motors were when it began.
    from: Vec<(String, f64)>,
    /// The user asked for it, so the machine stays at the start position.
    is_asked: bool,
    /// Loose gears can stand this far off, because the start position was not reached from below.
    play: f64,
    rounds: usize,
    looks: usize,
    /// A look showed lost steps, and a second one must agree before a count is corrected.
    is_warned: bool,
    /// How far each count was corrected, in the order of the numbers of a look.
    corrected: Vec<f64>,
}

enum Stage {
    /// The user was told at this time.
    Announced(Instant),
    /// The way to the start position is planned or runs.
    Going,
    /// Waits until this time.
    Settling(Instant),
    Looking(mpsc::Receiver<Finding>),
    /// The way back is planned or runs.
    Returning,
}

impl Arm {
    /// Whether a check moves the machine or looks. Until then, the user can do anything.
    pub(super) fn is_checking(&self) -> bool {
        let stage = self.check.as_ref().map(|check| &check.stage);
        stage.is_some_and(|stage| !matches!(stage, Stage::Announced(_)))
    }

    /// Watches the motors that count, and goes one step further in a check.
    pub(super) fn follow_step_check(&mut self) {
        if !self.zero.counts() {
            return;
        }
        self.watch_counts();
        self.follow_look_here();
        let is_quiet = self.is_quiet();
        let is_on_its_way = self.running == Some(Purpose::Steps) || self.planner.is_busy();
        let is_locked = self.may_move().is_err();
        let Some(check) = &self.check else {
            return self.announce_when_due();
        };
        match &check.stage {
            Stage::Announced(_) if !is_quiet || is_locked => self.end_check(None),
            Stage::Announced(since) if since.elapsed() >= self.zero_pause => self.go_to_start(),
            Stage::Going if !is_on_its_way => self.end_check(None),
            Stage::Settling(_) | Stage::Looking(_) if !is_quiet => self.end_check(None),
            Stage::Settling(until) if Instant::now() >= *until => match self.start_look_now() {
                Some(answer) => self.set_check_stage(Stage::Looking(answer)),
                None => self.end_check(Some(words::NO_CAMERA.into())),
            },
            Stage::Looking(answer) => match answer.try_recv() {
                Ok(finding) => self.judge_start(finding),
                Err(mpsc::TryRecvError::Disconnected) => self.judge_start(Finding::Unseen),
                Err(mpsc::TryRecvError::Empty) => {}
            },
            Stage::Returning if !is_on_its_way => {
                self.zero.interval.restart();
                self.end_check(None);
            }
            _ => {}
        }
    }

    /// Notices lost power, and counts the moves.
    fn watch_counts(&mut self) {
        let now = Instant::now();
        let mut positions = vec![];
        let mut is_lost = false;
        for motor in self.motors.iter().filter(|motor| motor.counts_position) {
            let state = self.bus.read(&motor.id).ok();
            is_lost |= self.zero.power.is_lost(&motor.id.0, state.as_ref(), now);
            positions.extend(state.and_then(|state| state.position));
        }
        if is_lost && self.knowledge.learned {
            if !matches!(&self.zero.trust, Trust::Unknown(why) if why == words::POWER_LOST) {
                let was_moving = !self.mover.is_resting();
                self.halt();
                if was_moving {
                    // The last goals lead on. They are read again, because the counts are new.
                    self.read_joints();
                    self.hold_here();
                }
                self.zero.looking = None;
                self.zero.trust = Trust::Unknown(words::POWER_LOST.into());
            }
            return;
        }
        let is_free = self.is_quiet() && self.running.is_none();
        self.zero.interval.follow(positions, is_free, now);
    }

    /// Tells the user that a check comes, when one is due and nothing else is going on.
    fn announce_when_due(&mut self) {
        let is_idle = self.is_quiet()
            && self.knowledge.learned
            && self.may_drive().is_ok()
            && self.running.is_none()
            && self.correction.is_none()
            && !self.desk.is_recording()
            && !self.watch.is_looking()
            && self.helps.returning.is_none()
            && self.helps.job.is_none()
            && !self.helps.stale;
        let pause = self.zero_pause;
        if !is_idle || !self.zero.interval.is_over(pause, Instant::now()) {
            return;
        }
        let can_see = (0..self.cameras.len()).any(|camera| !self.bumped.contains(&camera));
        if !self.zero.can_look() || !can_see {
            self.zero.interval.restart();
            // The window already asks to look again for a camera that was moved.
            if !self.zero.can_look() && !std::mem::replace(&mut self.zero.has_told, true) {
                self.notice = Some(words::NO_CAMERA.into());
            }
            return;
        }
        if let Ok(check) = self.new_check(false) {
            self.check = Some(check);
            self.notice = Some(words::ANNOUNCED.into());
        }
    }

    fn new_check(&self, is_asked: bool) -> Result<Check, String> {
        let motors = self.motors.iter().zip(self.motor_positions()?);
        let motors = motors.filter(|(motor, _)| motor.reports_position);
        let from: Vec<_> = motors.map(|(m, at)| (m.id.0.clone(), at)).collect();
        Ok(Check {
            stage: Stage::Announced(Instant::now()),
            corrected: vec![0.0; from.len()],
            from,
            is_asked,
            play: 0.0,
            rounds: 0,
            looks: 0,
            is_warned: false,
        })
    }

    /// Goes to the start position now, because the user asked. It moves motors.
    pub(super) fn begin_step_check(&mut self, is_asked: bool) -> Done {
        self.check = Some(self.new_check(is_asked)?);
        self.go_to_start();
        Ok(())
    }

    /// Asks the planner for the way to the start position. As in the learning, the last bit comes
    /// from below, so that loose gears rest on the same side.
    fn go_to_start(&mut self) {
        let start = match self.start_position().and_then(|start| {
            let names = start
                .iter()
                .map(|&(m, at)| (self.motors[m].id.0.clone(), at));
            let start: Vec<_> = names.collect();
            self.is_reachable(&start, AT_START)?;
            Ok(start)
        }) {
            Ok(start) => start,
            Err(reason) => return self.no_way(&reason),
        };
        let Some(check) = &mut self.check else { return };
        check.stage = Stage::Going;
        let take_up = learner::Plan::default().take_up;
        let below = start.iter().map(|(name, at)| (name.clone(), at - take_up));
        let below: Vec<_> = below.collect();
        let poses = if check.play > 0.0 {
            vec![start]
        } else {
            vec![below, start]
        };
        self.go_along(poses);
        if self.check.is_some() {
            self.notice = Some(match &self.zero.trust {
                Trust::Doubtful(why) if !self.is_first_round() => why.clone(),
                _ => words::CHECKING.into(),
            });
        }
    }

    fn is_first_round(&self) -> bool {
        self.check.as_ref().is_none_or(|check| check.rounds == 0)
    }

    /// Plans a way through these motor positions.
    fn go_along(&mut self, poses: Vec<Vec<(String, f64)>>) {
        let model = self.knowledge.model.as_ref().map(fingerprint);
        let steps = poses.into_iter().map(|motors| Step {
            name: String::new(),
            action: Action::Pose {
                motors: motors.into_iter().collect(),
            },
        });
        let sequence = Sequence {
            name: String::new(),
            model: model.unwrap_or_default(),
            steps: steps.collect(),
        };
        if let Err(reason) = self.plan(Purpose::Steps, sequence) {
            self.no_way(&reason);
        }
    }

    /// The planner found no way for the check.
    pub(super) fn no_way_for_check(&mut self, reason: &str) {
        match &mut self.check {
            // The place below the start position can be too low or past the range of a joint.
            Some(check) if matches!(check.stage, Stage::Going) && check.play == 0.0 => {
                check.play = learner::Plan::default().take_up;
                self.go_to_start();
            }
            _ => self.no_way(reason),
        }
    }

    fn no_way(&mut self, reason: &str) {
        self.zero.interval.restart();
        self.end_check(Some(words::no_way(reason.trim_end_matches('.'))));
    }

    /// The way to the start position is done.
    pub(super) fn at_start(&mut self) {
        if let Some(check) = &self.check
            && matches!(check.stage, Stage::Going)
        {
            self.set_check_stage(Stage::Settling(Instant::now() + SETTLE));
        }
    }

    fn set_check_stage(&mut self, stage: Stage) {
        if let Some(check) = &mut self.check {
            check.stage = stage;
        }
    }

    /// Ends the check where the machine is, with a last word for the user.
    pub(super) fn end_check(&mut self, words: Option<String>) {
        if self.check.take().is_none() {
            return;
        }
        let own = [words::ANNOUNCED, words::CHECKING];
        if self.notice.as_deref().is_some_and(|n| own.contains(&n)) {
            self.notice = None;
        }
        if words.is_some() {
            self.notice = words;
        }
    }

    /// Decides what follows a look at the start position.
    fn judge_start(&mut self, finding: Finding) {
        let Some(check) = &mut self.check else { return };
        match finding {
            Finding::CamerasMoved => {
                self.zero.interval.restart();
                self.go_back(Some(words::cameras_moved()));
            }
            Finding::Unseen => {
                check.looks += 1;
                if check.looks < LOOKS {
                    return self.set_check_stage(Stage::Settling(Instant::now() + LOOK_AGAIN));
                }
                self.zero.trust = Trust::Doubtful(words::unseen());
                self.end_check(Some(words::unseen()));
            }
            Finding::Found(found) => {
                let away = found.away_by(check.play);
                if away.is_empty() {
                    return self.stands_there(&found);
                }
                if !std::mem::replace(&mut check.is_warned, true) {
                    return self.set_check_stage(Stage::Settling(Instant::now() + LOOK_AGAIN));
                }
                check.rounds += 1;
                let is_far = found.off.iter().any(|off| off.abs() > FARTHEST);
                if is_far || check.rounds > ROUNDS {
                    return self.gave_up(&away);
                }
                let by = found.corrections().into_iter().map(|by| by.unwrap_or(0.0));
                let words = words::correcting(&away, &self.looked_names());
                self.zero.trust = Trust::Doubtful(words);
                match self.correct_looked(by.collect()) {
                    Ok(()) => self.go_to_start(),
                    Err(_) => self.gave_up(&away),
                }
            }
        }
    }

    /// Corrects the counts, given in the order of the numbers of a look, and remembers it.
    fn correct_looked(&mut self, by: Vec<f64>) -> Done {
        if let Some(check) = &mut self.check {
            for (sum, by) in check.corrected.iter_mut().zip(&by) {
                *sum += by;
            }
        }
        let start = self.start_position()?;
        let motors = start.into_iter().zip(by);
        self.correct_counts(motors.map(|((motor, _), by)| (motor, by)).collect())
    }

    /// All points are in their places. A count that was corrected gets the rest of its error too,
    /// and one that turned only a little with the others gets its old value back.
    fn stands_there(&mut self, found: &Found) {
        let Some(check) = &self.check else { return };
        let is_asked = check.is_asked;
        let corrected = check.corrected.clone();
        let mut slips = vec![0; corrected.len()];
        let by = corrected.iter().enumerate().map(|(motor, &sum)| {
            let whole = sum + found.off[motor];
            if sum == 0.0 {
                0.0
            } else if whole.abs() > found.least(motor) {
                slips[motor] = 1;
                found.off[motor]
            } else {
                -sum
            }
        });
        let by: Vec<f64> = by.collect();
        if by.iter().any(|by| *by != 0.0)
            && let Err(reason) = self.correct_looked(by)
        {
            return self.no_way(&reason);
        }
        self.zero.trust = Trust::Sure;
        self.zero.interval.restart();
        let counted = Counted {
            slips,
            unsure: vec![],
        };
        // After lost steps, the machine was not where the user saw it, so it does not go back.
        match uncounted::remark(&counted, &self.looked_names()) {
            Some(words) => self.end_check(Some(words)),
            None if is_asked => self.end_check(Some(words::NO_LOSS.into())),
            None => self.go_back(None),
        }
    }

    /// Goes back to where the machine was before the check, unless the user asked for the check.
    fn go_back(&mut self, words: Option<String>) {
        let Some(check) = &mut self.check else { return };
        if check.is_asked || self.zero.trust != Trust::Sure {
            return self.end_check(words);
        }
        check.stage = Stage::Returning;
        let from = check.from.clone();
        self.go_along(vec![from]);
        if self.check.is_some() {
            self.notice = words;
        }
    }

    /// A count is wrong and the pictures do not help to correct it.
    fn gave_up(&mut self, away: &[usize]) {
        let words = words::lost(away, &self.looked_names());
        self.end_check(None);
        self.halt();
        self.zero.trust = Trust::Unknown(words.clone());
        self.notice = Some(words);
    }
}
