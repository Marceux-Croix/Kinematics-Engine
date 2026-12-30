//! Runs the whole collection: plan, go there, touch, go up again, and collect.
//!
//! The height of the surface is not known at the start. The first contact is searched from a height
//! that is known to be free. After it, the rest is planned closer to the surface.

use crate::{
    Allowance, Contact, Failed, Problem, Report, TouchError,
    descent::{Met, Way, touch_twice},
    far_end::far_end,
    machine::Machine,
    motors::Motors,
    plan::{Approach, Heights, plan, plan_first},
    travel::travel,
    uncertainty::{size, tip_uncertainty},
};
use device::MotorBus;
use mechanism::Mechanism;
use motion::{ContactChecker, Surroundings, find_path};
use std::time::Duration;

/// The clearance of free moves: this many times the usual error of the tip, and at least this share
/// of the size of the machine.
const SURE: f64 = 2.0;
const LEAST: f64 = 0.02;
/// Space under all parts but the tip at a contact, as a share of the size. It is less than the
/// clearance, because the parts near the tip share most of its error.
const ROOM: f64 = 0.02;
/// With a clearance above this share of the size, the machine must be learned better first.
const MOST: f64 = 0.1;
/// Largest speed of the tip on the way down, as a share of the size for each second.
const FALL: f64 = 0.02;
/// How far below the free height the surface is searched, as a share of the size.
const SEARCH: f64 = 0.5;
/// Places at which the first contact is tried.
const FIRST: usize = 3;
/// Two touches of one place agree within this share of the size.
const STEADY: f64 = 0.01;
/// The usual error of a contact, as a share of the size.
const ERROR: f64 = 0.002;

/// Collects contacts of the tip with a surface below it. Moves motors.
pub struct Toucher<'a> {
    pub bus: &'a mut dyn MotorBus,
    /// Lets time pass.
    pub wait: &'a mut dyn FnMut(Duration),
    /// The learned machine, with the ends of its joints as ranges.
    pub model: &'a Mechanism,
    /// A height in the model above which every place around the machine is free, for example the
    /// lowest place that a moving part has reached.
    pub free_above: f64,
    pub allowance: Allowance,
}

/// The numbers of one run, in the length unit of the model.
struct Run<'a> {
    machine: Machine<'a>,
    size: f64,
    clearance: f64,
    /// Nothing is above this height but the machine.
    free: f64,
    allowance: Allowance,
    report: Report,
}

impl Toucher<'_> {
    /// Collects contacts. An error means that nothing has moved. When the run ends early, the report
    /// says why and has the contacts until then.
    pub fn run(&mut self) -> Result<Report, TouchError> {
        self.allowance.check()?;
        let tip = far_end(self.model).ok_or(TouchError::NoTip)?;
        // The estimator counts the parts from the first one that moves.
        let link = tip.link.0.checked_sub(1).ok_or(TouchError::NoTip)?;
        let size = size(self.model, &tip);
        let clearance = (SURE * tip_uncertainty(self.model, &tip)).max(LEAST * size);
        if clearance.is_nan() || clearance > MOST * size {
            return Err(TouchError::TooUncertain);
        }
        let mut motors = Motors::new(self.bus, self.wait, self.model)?;
        let here = motors.read()?.positions;
        let mut run = Run {
            machine: Machine::new(self.model, tip, &motors.infos, here)?,
            size,
            clearance,
            // The lowest place that a part has reached must count as above it.
            free: self.free_above - 1e-3 * size,
            allowance: self.allowance,
            report: Report {
                contacts: vec![],
                failed: vec![],
                ended: None,
                link,
                error: ERROR * size,
            },
        };
        let heights = run.first_heights();
        let first = run.plan_first(heights, FIRST.min(self.allowance.contacts));
        if first.is_empty() {
            return Err(TouchError::NoPlace);
        }
        motors.limit(self.allowance.speed, self.allowance.torque)?;
        run.report.ended = run.collect(&mut motors, first, heights).err();
        Ok(run.report)
    }
}

impl Run<'_> {
    /// Heights for the first contact, for which only the free height is known.
    fn first_heights(&self) -> Heights {
        let hover = self.free + self.machine.tip_radius() + 2.0 * self.clearance;
        Heights {
            hover,
            surface: hover - 0.5 * SEARCH * self.size,
            deepest: hover - SEARCH * self.size,
            free: self.free,
            room: ROOM * self.size,
        }
    }

    /// Heights for the other contacts, near the ones that were made.
    fn next_heights(&self) -> Option<Heights> {
        let heights = self.report.contacts.iter().map(|contact| contact.height);
        let surface = heights.max_by(f64::total_cmp)?;
        Some(Heights {
            hover: surface + 2.0 * self.clearance,
            surface,
            deepest: surface - 2.0 * self.clearance,
            free: self.free,
            room: ROOM * self.size,
        })
    }

    /// What must stay free in a move at these heights: everything below the hover height, but not
    /// the places where the machine has been.
    fn surroundings(&self, heights: Heights) -> Surroundings {
        let below = heights.hover - 2.0 * self.clearance - self.machine.tip_radius();
        Surroundings {
            table: Some(below.min(self.free - self.clearance)),
            ..Default::default()
        }
    }

    /// Places for the first contact, from which the tip can go the deepest.
    fn plan_first(&self, heights: Heights, count: usize) -> Vec<Approach> {
        let around = self.surroundings(heights);
        let checker = ContactChecker::new(self.machine.model, &around, self.clearance);
        plan_first(&self.machine, &checker, heights, count, self.sizes())
    }

    /// The size of the machine and the usual error of a contact.
    fn sizes(&self) -> [f64; 2] {
        [self.size, ERROR * self.size]
    }

    fn plan(&self, heights: Heights, count: usize) -> Vec<Approach> {
        let around = self.surroundings(heights);
        let checker = ContactChecker::new(self.machine.model, &around, self.clearance);
        plan(&self.machine, &checker, heights, count, self.sizes())
    }

    /// Makes the first contact at one of the places of `first`, and then all others.
    fn collect(
        &mut self,
        motors: &mut Motors,
        first: Vec<Approach>,
        heights: Heights,
    ) -> Result<(), TouchError> {
        let tries = first.len();
        for (number, approach) in first.into_iter().enumerate() {
            self.contact(motors, &approach, heights, number)?;
            if !self.report.contacts.is_empty() {
                break;
            }
        }
        let heights = self.next_heights().ok_or(TouchError::NoSurface(tries))?;
        let used = self.report.contacts.len() + self.report.failed.len();
        let left = self.allowance.contacts.saturating_sub(used);
        let mut missed = 0;
        for (number, approach) in self.plan(heights, left).into_iter().enumerate() {
            self.contact(motors, &approach, heights, used + number)?;
            let last = self.report.failed.last();
            let is_miss = last.is_some_and(|failed| {
                failed.number == used + number && failed.problem == Problem::NothingThere
            });
            missed = if is_miss { missed + 1 } else { 0 };
            // The first contact was then on something that stands on the surface.
            if missed == FIRST && self.report.contacts.len() == 1 {
                return Err(TouchError::NoSurface(missed));
            }
        }
        Ok(())
    }

    /// Goes to one place, touches twice and goes up again.
    fn contact(
        &mut self,
        motors: &mut Motors,
        approach: &Approach,
        heights: Heights,
        number: usize,
    ) -> Result<(), TouchError> {
        let here = self.machine.joints(&motors.read()?.positions);
        let around = self.surroundings(heights);
        let checker = ContactChecker::new(self.machine.model, &around, self.clearance);
        let speed = self.allowance.speed;
        let Ok(path) = find_path(&checker, &self.machine.ranges, &here, &approach.hover) else {
            self.fail(number, Problem::NoWay);
            return Ok(());
        };
        travel(motors, &self.machine, &path, speed)?;
        let way = Way {
            deepest: heights.deepest,
            clearance: self.clearance,
            room: heights.room,
            fall: FALL * self.size,
            free: self.free,
            speed,
        };
        let met = touch_twice(motors, &self.machine, &approach.hover, way)?;
        let low = self.machine.joints(&motors.read()?.positions);
        // Straight up first, because a straight way of the joints can lead a little down.
        let above = self.machine.raised(&low, self.clearance);
        let up: Vec<_> = [Some(low), above, Some(approach.hover.clone())]
            .into_iter()
            .flatten()
            .collect();
        travel(motors, &self.machine, &up, speed)?;
        self.judge(met, heights, number);
        Ok(())
    }

    /// Keeps a contact, or notes why it is none.
    fn judge(&mut self, met: Option<Met>, heights: Heights, number: usize) {
        let Some(met) = met else {
            return self.fail(number, Problem::NothingThere);
        };
        if met.repeat > STEADY * self.size {
            return self.fail(number, Problem::Unsteady);
        }
        let is_first = self.report.contacts.is_empty();
        if !is_first && met.height > heights.surface + 1.5 * self.clearance {
            return self.fail(number, Problem::SomethingOnIt);
        }
        self.report.contacts.push(Contact {
            motors: met.motors,
            height: met.height,
            repeat: met.repeat,
        });
    }

    fn fail(&mut self, number: usize, problem: Problem) {
        self.report.failed.push(Failed { number, problem });
    }
}
