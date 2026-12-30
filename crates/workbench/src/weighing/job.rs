//! The weighing on its own thread. It moves motors and runs under the rules of learning: the
//! same progress, the same Stop. Each way between two positions is planned around the floor
//! and the boxes. The motors get their own limits back at the end.

use super::{Told, report};
use crate::{
    knowledge::clearance,
    learning::{self, Learning, News},
    own_limits::OwnLimits,
};
use mechanism::Mechanism;
use motion::{ContactChecker, Surroundings, find_path};
use safety::{GuardedBus, messages::Mode};
use std::{
    sync::mpsc::{Receiver, RecvTimeoutError},
    thread,
    time::Duration,
};
use weights::{
    Event, Gravity, KnownWeight, Limits, MeasureSettings, PlanSettings, Setup, Up, Way, measure,
    plan,
};

/// Low speed (radians per second) and torque (share of the rated torque). The torque must
/// still carry the machine, and it stays under the load that stops the machine.
const LIMITS: Limits = Limits {
    speed: 0.6,
    torque: 0.7,
};
/// How often a waiting job looks whether the machine was stopped.
const LOOK: Duration = Duration::from_millis(50);

/// What one weighing needs.
pub struct Run {
    pub bus: GuardedBus,
    pub model: Mechanism,
    /// The floor and the marked boxes.
    pub around: Surroundings,
    pub way: Way,
    pub up: Up,
    pub weight: Option<KnownWeight>,
    /// Positions for each joint.
    pub positions: usize,
    /// Answers of the person who fastens the known weight.
    pub answers: Receiver<bool>,
}

/// Starts the weighing. The caller has the confirmation that the area is clear.
pub fn start(run: Run) -> Learning {
    let own = OwnLimits(run.bus.clone());
    let guard = run.bus.clone();
    learning::run(run.bus.clone(), move |bus, tell| {
        // Dropped when this thread ends, after the last use of the motors.
        let _own = own;
        let result = weigh(run, guard, &mut bus.needing_ready(), tell);
        let _ = tell.send(News::Weighing(Box::new(Told::Ended(result))));
        Ok(())
    })
}

fn weigh(
    run: Run,
    guard: GuardedBus,
    bus: &mut learning::Cancellable,
    tell: &std::sync::mpsc::Sender<News>,
) -> Result<Box<super::Found>, String> {
    let words = |error: weights::Error| error.to_string();
    let checker = ContactChecker::new(&run.model, &run.around, clearance(&run.model));
    let ranges: Vec<[f64; 2]> = run.model.joints.iter().map(|j| j.range.value).collect();
    let allowed = |joints: &[f64]| checker.is_free(joints);
    let route = |from: &[f64], to: &[f64]| find_path(&checker, &ranges, from, to).ok();
    let settings = PlanSettings {
        positions: run.positions,
        ..PlanSettings::new(ranges.clone())
    };
    let gravity = Gravity::new(&run.model).map_err(words)?;
    let plan = plan(&gravity, run.up, &settings, &allowed).map_err(words)?;
    if plan.joints.iter().all(|joint| joint.positions.is_empty()) {
        return Err("no joint has room to be measured".into());
    }
    let holding = matches!(run.way, Way::Holding);
    let settings = MeasureSettings {
        way: run.way,
        ..MeasureSettings::holding(LIMITS)
    };
    // Only holding needs a known weight, which runs some positions once more.
    let weight = run.weight.filter(|_| holding);
    let again = |count: usize| count.min(settings.weighted_positions) * weight.is_some() as usize;
    let total: usize = plan
        .joints
        .iter()
        .map(|joint| joint.positions.len() + again(joint.positions.len()))
        .sum();
    let kilograms = !holding || weight.is_some();
    let setup = Setup {
        mechanism: &run.model,
        up: run.up,
        // No motor interface tells a rated torque.
        rated_torque: vec![],
        weight,
    };
    let tell_about = |told: Told| {
        let _ = tell.send(News::Weighing(Box::new(told)));
    };
    let mut done = 0;
    let outcome = measure(
        bus,
        &mut thread::sleep,
        &setup,
        &plan,
        &settings,
        &route,
        &mut |event| match event {
            Event::Joint(motor) => tell_about(Told::Motor(motor)),
            Event::Progress { .. } => {
                done += 1;
                let _ = tell.send(News::Progress(done as f64 / total as f64));
            }
            Event::Segment(entry) => {
                tell_about(Told::Segment(report::segment(entry, kilograms)));
            }
            Event::Fasten(_, on) => {
                tell_about(Told::Ask(Some(on)));
                wait_for(on, &run.answers, &guard);
                tell_about(Told::Ask(None));
            }
        },
    )
    .map_err(words)?;
    Ok(Box::new(super::Found {
        report: report::finished(&outcome, &run.model),
        weights: outcome.weights,
    }))
}

/// Waits until the person says that the weight is on or off. Stop drops the sender, and a
/// stop of the safety process ends the wait too. The next move of the job then fails.
fn wait_for(on: bool, answers: &Receiver<bool>, guard: &GuardedBus) {
    loop {
        match answers.recv_timeout(LOOK) {
            Ok(answer) if answer == on => return,
            Ok(_) => {}
            Err(RecvTimeoutError::Disconnected) => return,
            Err(RecvTimeoutError::Timeout) if guard.mode().0 != Mode::Ready => return,
            Err(RecvTimeoutError::Timeout) => {}
        }
    }
}
