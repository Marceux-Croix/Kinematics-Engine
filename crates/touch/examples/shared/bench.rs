//! The learned machine on a simulated hard table, ready to touch it.

use crate::lesson::Lesson;
use estimator::to_mechanism;
use mechanism::Mechanism;
use motion::{ContactChecker, Surroundings};
use sim::{Clock, Gears, HardTable, Pressed, Readings, SimMotorBus, SimWorld};
use std::{f64::consts::TAU, time::Duration};
use touch::{Allowance, Report, TouchError, Toucher};

/// Steps of a usual encoder on each turn.
const ENCODER: f64 = 4096.0;
/// What the search for the joint ends keeps free, in radians.
const MARGIN: f64 = 0.035;

/// What a run gave, and what really happened.
pub struct Ran {
    pub report: Result<Report, TouchError>,
    /// Largest force on the table in newtons.
    pub force: f64,
    pub time: Duration,
    /// The part and the spot on it that touched, for each time that something touched.
    pub spots: Vec<Pressed>,
}

/// Returns the model that the pictures gave, with the ranges that the search for the joint ends
/// would find.
pub fn learned_model(lesson: &Lesson) -> Mechanism {
    let design = &lesson.case.design;
    let motors: Vec<_> = design
        .mechanism
        .actuators
        .iter()
        .map(|a| a.address.clone())
        .collect();
    let mut model = to_mechanism(&lesson.fit, &lesson.case.seen, &motors);
    let turns = std::f64::consts::PI;
    for (joint, learned) in model.joints.iter_mut().enumerate() {
        let [low, high] = design.mechanism.joints[joint].range.value;
        let ends = [low.max(-turns) + MARGIN, high.min(turns) - MARGIN];
        let ratio = lesson.fit.ratios[joint];
        learned.range.value = ends.map(|end| ratio * (end - design.start[joint]));
    }
    model
}

/// Lets the machine touch the table.
pub fn touch_table(
    lesson: &Lesson,
    model: &Mechanism,
    gears: Gears,
    table: HardTable,
    readings: Readings,
    allowance: Allowance,
) -> Ran {
    let clock = Clock::manual();
    let world = SimWorld::new(lesson.case.design.clone(), clock.clone());
    world.put_on(table, gears);
    let mut bus = SimMotorBus::with_readings(
        world.clone(),
        Readings {
            position_step: TAU / ENCODER,
            ..readings
        },
    );
    let around = Surroundings::default();
    let checker = ContactChecker::new(model, &around, 0.0);
    let start = &lesson.case.seen.motors[0];
    let visited = lesson.case.seen.motors.iter().filter_map(|motors| {
        let turns = motors.iter().zip(start).zip(&lesson.fit.ratios);
        checker.lowest(
            &turns
                .map(|((at, start), ratio)| ratio * (at - start))
                .collect::<Vec<_>>(),
        )
    });
    let free_above = visited.fold(f64::INFINITY, f64::min);
    let mut spots: Vec<Pressed> = vec![];
    let mut was_pressed = false;
    let mut wait = |time| {
        clock.wait(time);
        let (now, _) = world.pressed();
        if let Some(now) = now {
            // The spot at the hardest moment counts, not the first one that grazes.
            let same = spots.last_mut().filter(|_| was_pressed);
            match same {
                Some(last) if now.force <= last.force => {}
                Some(last) => *last = now,
                None => spots.push(now),
            }
        }
        was_pressed = now.is_some();
    };
    let report = Toucher {
        bus: &mut bus,
        wait: &mut wait,
        model,
        free_above,
        allowance,
    }
    .run();
    Ran {
        report,
        force: world.pressed().1,
        time: clock.now(),
        spots,
    }
}
