//! Finds out whether a machine with a loaded model stands at the start position of its learning
//! run. Nothing moves for it.

use super::{helps::AT_START, *};
use crate::zero::{Looking, Trust, look, words};
use learner::{Finding, Found};
use std::sync::mpsc;

/// The pictures tell a turn well up to this angle (radians), which is about the turn between two
/// looks of the learning. From a machine that is farther away, the first move could go wrong.
const NEAR: f64 = 0.1;

impl Arm {
    /// Says why the machine must not be driven with the model now.
    pub(super) fn may_drive(&self) -> Done {
        self.may_move()?;
        self.zero.may_drive()
    }

    /// Says why the present pose must not be kept: the counts are not sure, or the machine is not
    /// where the user left it, because it looks for lost steps.
    pub(super) fn knows_its_place(&self) -> Done {
        self.zero.may_drive()?;
        match self.is_checking() {
            true => Err("Wait until the machine has looked for lost steps.".into()),
            false => Ok(()),
        }
    }

    /// The command that compares the pictures with those of the start position. When the counts are
    /// nearly right, the machine goes there first, which moves motors.
    pub(super) fn check_start(&mut self) -> Done {
        self.can_check_start()?;
        if !self.zero.can_look() {
            return Err(words::NO_PICTURES.into());
        }
        if matches!(self.zero.trust, Trust::Unknown(_)) {
            return self.look_here(false);
        }
        self.may_move()?;
        self.begin_step_check(true)
    }

    /// A person says that the machine stands at the start position. The pictures may prove the
    /// opposite, and otherwise the person is right.
    pub(super) fn stands_at_start(&mut self, it_stands_there: bool) -> Done {
        if !it_stands_there {
            return Err("Confirm that the machine stands exactly where the learning began.".into());
        }
        self.can_check_start()?;
        if self.zero.trust == Trust::Sure {
            return Err("The start position is already known.".into());
        }
        if self.zero.can_look() {
            return self.look_here(true);
        }
        self.measuring_motors_are_there()?;
        self.accept(&[], words::CONFIRMED)
    }

    /// Whether there is a start position to check, and the machine rests.
    fn can_check_start(&self) -> Done {
        if !self.zero.counts() {
            return Err("The motors of this machine measure their positions.".into());
        }
        if self.learning.is_some() {
            return Err(LEARNING.into());
        }
        if self.knowledge.model.is_none() || !self.knowledge.learned {
            return Err(NOT_LEARNED.into());
        }
        if !self.is_quiet() || self.zero.looking.is_some() {
            return Err("Wait until the machine rests.".into());
        }
        Ok(())
    }

    /// Whether no motion runs or is planned.
    pub(super) fn is_quiet(&self) -> bool {
        self.mover.is_resting() && !self.planner.is_busy() && self.learning.is_none()
    }

    /// Looks at the machine where it stands. `is_confirmed` tells that a person says that this is
    /// the start position.
    pub(super) fn look_here(&mut self, is_confirmed: bool) -> Done {
        self.measuring_motors_are_there()?;
        let answer = self.start_look_now().ok_or(words::NO_PICTURES)?;
        self.zero.looking = Some(Looking {
            answer,
            is_confirmed,
        });
        Ok(())
    }

    /// Takes the pictures and compares them, beside the control loop.
    pub(super) fn start_look_now(&self) -> Option<mpsc::Receiver<Finding>> {
        let start = self.zero.start.clone()?;
        let cameras = self.cameras.iter().cloned().enumerate();
        let cameras = cameras.map(|(n, camera)| (camera, !self.bumped.contains(&n)));
        Some(look::start(start, cameras.collect()))
    }

    /// The motor positions of the start position, as (number of the motor, position).
    pub(super) fn start_position(&self) -> Result<Vec<(usize, f64)>, String> {
        let motors = self.motors.iter().enumerate();
        let motors = motors.filter(|(_, motor)| motor.reports_position);
        let motors: Vec<usize> = motors.map(|(index, _)| index).collect();
        let names = motors.iter().map(|&motor| &self.motors[motor].id.0);
        let start = self.zero.start.as_deref();
        let is_same = start.is_none_or(|start| names.eq(start.motors()));
        if motors.len() != self.knowledge.reference.len() || !is_same {
            return Err("These are not the motors of the learning. Learn again.".into());
        }
        let reference = self.knowledge.reference.iter().copied();
        Ok(motors.into_iter().zip(reference).collect())
    }

    /// The pictures can only be compared when the motors that measure are where they were.
    fn measuring_motors_are_there(&self) -> Done {
        let now = self.motor_positions()?;
        for (motor, start) in self.start_position()? {
            let info = &self.motors[motor];
            if !info.counts_position && (now[motor] - start).abs() > AT_START {
                return Err(words::not_at_start(&info.id.0));
            }
        }
        Ok(())
    }

    /// The names of the motors, in the order of the numbers of a look.
    pub(super) fn looked_names(&self) -> Vec<MotorAddress> {
        let motors = self.motors.iter().filter(|motor| motor.reports_position);
        motors.map(|m| MotorAddress(m.id.0.clone())).collect()
    }

    /// Takes over a finished look at the machine where it stands.
    pub(super) fn follow_look_here(&mut self) {
        let Some(looking) = &self.zero.looking else {
            return;
        };
        let finding = match looking.answer.try_recv() {
            Ok(finding) => finding,
            Err(mpsc::TryRecvError::Empty) => return,
            Err(mpsc::TryRecvError::Disconnected) => Finding::Unseen,
        };
        let is_confirmed = looking.is_confirmed;
        self.zero.looking = None;
        let done = match finding {
            Finding::Found(found) if !found.away.is_empty() => self.stands_beside(&found),
            Finding::Found(found) if found.hidden.is_empty() || is_confirmed => {
                self.accept(&found.clear_off(), words::SURE)
            }
            Finding::Found(found) => Err(words::hidden(&found.hidden, &self.looked_names())),
            Finding::CamerasMoved if is_confirmed => self.accept(&[], words::CONFIRMED),
            Finding::CamerasMoved => Err(words::cameras_moved()),
            // The camera stands right and does not see the machine there, so a person can be wrong.
            Finding::Unseen => Err(words::unseen()),
        };
        if let Err(why) = done {
            self.zero.trust = Trust::Unknown(why);
        }
    }

    /// The machine stands elsewhere. When it is near, the pictures give the counts, and the machine
    /// may go to its start position to make sure.
    fn stands_beside(&mut self, found: &Found) -> Done {
        let names = self.looked_names();
        let is_near = found.off.iter().all(|off| off.abs() <= NEAR) && found.hidden.is_empty();
        if !is_near {
            return Err(words::far(&found.away, &found.off, &names));
        }
        self.set_counts(&found.clear_off())?;
        self.zero.trust = Trust::Doubtful(words::near(&found.away, &found.off, &names));
        Ok(())
    }

    /// Trusts the counts from now on. The machine stands this far from its start position.
    fn accept(&mut self, off: &[f64], notice: &str) -> Done {
        self.set_counts(off)?;
        self.zero.trust = Trust::Sure;
        self.zero.interval.restart();
        self.notice = Some(notice.into());
        Ok(())
    }

    /// Makes every counting motor say that it stands at the start position, plus `off`.
    fn set_counts(&mut self, off: &[f64]) -> Done {
        let now = self.motor_positions()?;
        let start = self.start_position()?;
        let wanted = start.into_iter().enumerate().map(|(number, (motor, at))| {
            let off = off.get(number).copied().unwrap_or(0.0);
            (motor, at + off - now[motor])
        });
        self.correct_counts(wanted.collect())
    }

    /// Corrects the positions of counting motors by these angles. Nothing moves.
    pub(super) fn correct_counts(&mut self, by: Vec<(usize, f64)>) -> Done {
        let failed = |error: DeviceError| error.to_string();
        for (motor, by) in by {
            let info = &self.motors[motor];
            if info.counts_position && by != 0.0 {
                self.bus.correct_count(&info.id, by).map_err(failed)?;
            }
        }
        self.motors = self.bus.scan().map_err(failed)?;
        self.goals.fill(None);
        // The new counts are no jump, and the way to them is no move.
        self.zero.power.restart();
        self.zero.interval.restart();
        self.read_joints();
        Ok(())
    }
}
