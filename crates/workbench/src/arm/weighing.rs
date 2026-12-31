//! The commands that weigh the parts, and what the weighing gives.

use super::*;
use crate::weighing::{Found, Running, Told, check, job};
use mechanism::LinkId;
use motion::find_tip;
use protocol::{SIMULATION_ONLY, Weighing};
use std::sync::mpsc;
use weights::{KnownWeight, Scale, Way};

impl Arm {
    /// Starts the weighing on a thread beside the control loop. It moves motors.
    pub(super) fn weigh_parts(&mut self, area_is_clear: bool, known_grams: Option<f64>) -> Done {
        if !area_is_clear {
            return Err(LOCKED.into());
        }
        self.may_drive()?;
        let calculating = self.helps.job.is_some() || self.helps.stale;
        if !self.mover.is_resting() || self.planner.is_busy() || self.desk.is_recording() {
            return Err("Wait until the machine rests.".into());
        }
        if calculating {
            return Err("The program still calculates the machine. Wait until it is done.".into());
        }
        let model = self.knowledge.model.as_ref();
        let model = model
            .filter(|_| self.knowledge.learned)
            .ok_or(NOT_LEARNED)?;
        check::model(model)?;
        let up = check::up(model)?;
        if self.knowledge.floor.is_none() {
            return Err("The program does not know how low the machine can safely go. Learn the machine again.".into());
        }
        let states = check::readings(model, &mut self.bus.clone())?;
        let way = check::way(&states, self.weigh_repeats)?;
        let weight = match known_grams {
            None => None,
            Some(grams) if !(grams.is_finite() && grams > 0.0) => {
                return Err("The known weight must be more than zero.".into());
            }
            Some(grams) => {
                let tip = find_tip(model).ok_or("The program knows no tip for the weight.")?;
                Some(KnownWeight {
                    link: LinkId(tip.link.0),
                    point: tip.point,
                    kilograms: grams / 1000.0,
                })
            }
        };
        let around = self.knowledge.surroundings();
        let checker = ContactChecker::new(model, &around, clearance(model));
        if !checker.is_free(&self.present()?) {
            return Err(
                "The machine touches something where it is now. Move it free first.".into(),
            );
        }
        let model = model.clone();
        // Power gives the unit by itself.
        let unneeded = weight.is_some() && way != Way::Holding;
        self.halt();
        self.notice = unneeded.then(|| {
            "These motors report power, which needs no known weight. Do not fasten one.".into()
        });
        self.drafts.clear();
        self.watch.watch(false);
        let (answers, received) = mpsc::channel();
        let run = job::Run {
            bus: self.bus.clone(),
            model,
            around,
            way,
            up,
            weight,
            positions: self.weigh_positions,
            answers: received,
        };
        self.weighing.running = Some(Running {
            joint: None,
            ask: None,
            answers,
        });
        self.weighing.report = Some(Weighing::default());
        self.changed = true;
        self.learning = Some((job::start(run), 0.0));
        Ok(())
    }

    /// The person put the known weight on or took it off.
    pub(super) fn weight_is_fastened(&mut self, on: bool) -> Done {
        if self.mode != Mode::Ready {
            return Err(LOCKED.into());
        }
        let running = self.weighing.running.as_mut();
        let running = running.filter(|r| r.ask == Some(on));
        let running = running.ok_or("The program does not wait for that.")?;
        running.ask = None;
        // A job that just ended does not listen.
        let _ = running.answers.send(on);
        Ok(())
    }

    /// Takes over what the weighing tells.
    pub(super) fn follow_weighing(&mut self, told: Told) {
        let Some(running) = &mut self.weighing.running else {
            return;
        };
        match told {
            Told::Motor(motor) => {
                let model = self.knowledge.model.as_ref();
                running.joint = model.and_then(|model| {
                    let name = &model.actuators.get(motor)?.address;
                    let mut terms = model.actuation.terms.iter();
                    Some(terms.find(|term| term.motor == *name)?.joint.0)
                });
            }
            Told::Ask(ask) => running.ask = ask,
            Told::Segment(segment) => {
                if let Some(report) = &mut self.weighing.report {
                    report.segments.push(segment);
                    self.changed = true;
                }
            }
            Told::Ended(result) => self.weighed(result),
        }
    }

    /// The weighing ended. A finished one gives the model its weights.
    fn weighed(&mut self, result: Result<Box<Found>, String>) {
        self.weighing.running = None;
        self.changed = true;
        match result {
            Ok(found) => {
                let in_kilograms = found.weights.scale == Scale::Kilograms;
                if let Some(model) = self.knowledge.model.as_mut().filter(|_| in_kilograms) {
                    found.weights.give(model);
                    self.recorder.model("weights", model);
                }
                let what = if in_kilograms {
                    "The weights of the parts were estimated."
                } else {
                    "Only the proportions of the weights were found, so the model got no weights."
                };
                self.notice = Some(format!("{what} {SIMULATION_ONLY}"));
                self.weighing.report = Some(found.report);
            }
            Err(reason) => {
                self.weighing.report = None;
                let mut notice = format!("The weighing ended: {reason}. No weights changed.");
                // When the safety process stopped the machine, its reason says more.
                if let (Mode::Stopped, Some(reason)) = self.bus.mode() {
                    notice.push(' ');
                    notice.push_str(&reason);
                }
                self.notice = Some(notice);
            }
        }
    }

    /// Forgets a running weighing, which ends its wait for a person.
    pub(super) fn drop_weighing(&mut self) {
        if self.weighing.running.take().is_some() {
            self.weighing.report = None;
            self.changed = true;
        }
    }
}
