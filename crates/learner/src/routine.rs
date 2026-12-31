//! The learning routine: small moves of one motor at a time, then mixed moves.
//!
//! When a camera is bumped, the pictures from before stay useful. The camera then
//! counts as a new one from its new place, and the single moves are repeated for
//! it.

use crate::{
    draft::Draft,
    explore::Explorer,
    homing::{Counted, Homing},
    lane::SendTracker,
    look::{Eyes, LearnError},
    rest::Rest,
    start_look::StartLook,
    watcher::Watcher,
};
use device::{Camera, MotorBus, MotorId};
use estimator::Observations;
use std::{collections::VecDeque, time::Duration};
use vision::Steady;

/// The sizes of the moves of the learning routine.
pub struct Plan {
    /// Farthest move of a motor from its start, in radians.
    pub reach: f64,
    /// Farthest move of a motor from its start, in radians, for an answer that needs more
    /// than `reach`. The way there goes step by step, and ends where something holds a motor.
    /// Only a motor that moves its part very little goes as far as this.
    pub widest: f64,
    /// Largest move between two looks. The tracker must bridge it.
    pub step: f64,
    /// Each pose is reached from this far below, in radians. It must be more than
    /// the play in the gears.
    pub take_up: f64,
    /// Pictures averaged for each look.
    pub pictures: usize,
}

impl Default for Plan {
    fn default() -> Self {
        Self {
            reach: 0.45,
            widest: 2.4,
            step: 0.09,
            take_up: 0.05,
            pictures: 4,
        }
    }
}

/// Everything that the learning needs from outside.
pub struct Tools<'a> {
    pub bus: &'a mut dyn MotorBus,
    pub cameras: &'a mut [Box<dyn Camera>],
    pub wait: &'a mut dyn FnMut(Duration),
    /// Makes one tracker for one camera.
    pub tracker: &'a dyn Fn() -> SendTracker,
    pub explorer: &'a mut dyn Explorer,
    /// Hears how much is done, from 0 to 1.
    pub progress: &'a mut dyn FnMut(f64),
    /// Hears each new answer of the explorer, for a display. Before the first answer it hears
    /// what the cameras saw so far.
    pub draft: &'a mut dyn FnMut(Draft),
    /// Hears each picture of the resting machine.
    pub rest: &'a mut dyn FnMut(Rest),
}

/// What the cameras saw. Each place where a camera stood is one view, and counts
/// as a camera in `seen`.
pub struct Watched {
    /// The motor positions of every look and the places of every followed point.
    pub seen: Observations,
    /// The present view of each camera, as an index of the cameras in `seen`.
    pub views: Vec<usize>,
    /// The first picture of each present view, at the reference pose.
    pub steady: Vec<Steady>,
    /// What the pictures tell about motors that only count their steps.
    pub counted: Counted,
    /// What the start position looks like, for a machine with such motors.
    pub start_look: Option<StartLook>,
}

/// Mixed poses that the progress display expects.
const USUAL_MIXES: usize = 24;

/// Moves the arm around its present pose and returns what the cameras saw.
pub fn watch_arm(tools: Tools, plan: &Plan) -> Result<Watched, LearnError> {
    let motors = motors_with_positions(tools.bus)?;
    if motors.is_empty() {
        return Err(LearnError::NoMotors);
    }
    let count = motors.len();
    let homing = Homing::new(counting(tools.bus, &motors)?);
    let mut eyes = Eyes {
        bus: tools.bus,
        cameras: tools.cameras,
        wait: tools.wait,
        shift: vec![0.0; count],
        motors,
        pictures: plan.pictures,
    };
    let start = eyes.positions()?;
    let seen = Observations::default();
    let mut watcher = Watcher::new(seen, eyes, tools.tracker, plan, start, tools.rest);
    watcher.homing = homing;
    watcher.begin()?;
    let guide = Guide {
        explorer: tools.explorer,
        progress: tools.progress,
        draft: tools.draft,
        mixes: USUAL_MIXES,
    };
    watch(watcher, moves_alone(count, plan.reach), guide)
}

/// The motors that tell where they are, in the order in which the machine names them.
pub(crate) fn motors_with_positions(bus: &mut dyn MotorBus) -> Result<Vec<MotorId>, LearnError> {
    let motors = bus.scan()?.into_iter();
    let motors = motors.filter(|motor| motor.reports_position);
    Ok(motors.map(|motor| motor.id).collect())
}

/// Whether each motor only counts its steps.
pub(crate) fn counting(
    bus: &mut dyn MotorBus,
    motors: &[MotorId],
) -> Result<Vec<bool>, LearnError> {
    let all = bus.scan()?;
    let counts = |id: &MotorId| all.iter().any(|m| m.id == *id && m.counts_position);
    Ok(motors.iter().map(counts).collect())
}

/// Each motor with its turns alone, one to each side.
pub(crate) fn moves_alone(motors: usize, reach: f64) -> VecDeque<(usize, f64)> {
    (0..motors)
        .flat_map(|motor| [(motor, -reach), (motor, reach)])
        .collect()
}

/// What chooses the mixed poses, and who hears of the run.
pub(crate) struct Guide<'a> {
    pub explorer: &'a mut dyn Explorer,
    pub progress: &'a mut dyn FnMut(f64),
    pub draft: &'a mut dyn FnMut(Draft),
    /// Mixed poses that the progress display expects.
    pub mixes: usize,
}

/// Goes through the moves of one motor `alone`, and then through the poses that the explorer
/// chooses. The views of the watcher must be open.
pub(crate) fn watch(
    mut watcher: Watcher,
    mut alone: VecDeque<(usize, f64)>,
    guide: Guide,
) -> Result<Watched, LearnError> {
    let plan = watcher.plan;
    let mut done = vec![];
    let mut mixes = 0;
    let mut has_answer = false;
    loop {
        let expected = done.len() + alone.len() + guide.mixes.max(mixes + 1);
        (guide.progress)((done.len() + mixes) as f64 / expected as f64);
        let single = alone.pop_front();
        // Motors that only count their steps are checked with the followed places at each pose.
        let may_go_on = single.is_none() && watcher.homing.is_none();
        let planned = may_go_on.then(|| guide.explorer.planned()).flatten();
        let target = match (single, planned) {
            (Some((motor, turn)), _) => {
                let mut target = watcher.start.clone();
                target[motor] += turn;
                target
            }
            (None, Some(planned)) => {
                watcher.go_on();
                planned
            }
            (None, None) => {
                watcher.settle();
                let explorer = &mut *guide.explorer;
                let seen = &watcher.seen;
                let target = explorer
                    .farther(seen, plan.widest)
                    .or_else(|| explorer.next(seen, plan.reach))
                    .or_else(|| explorer.farther(seen, plan.widest));
                if let Some(fit) = explorer.answer() {
                    watcher.tell(guide.draft, Some(&fit));
                    watcher.firm.learn(fit);
                    has_answer = true;
                }
                let Some(target) = target else { break };
                target
            }
        };
        if watcher.visit(&target)? {
            // The new view has not seen any motor move alone yet.
            alone.extend(done.drain(..));
            alone.extend(single);
        } else if single.is_some() {
            done.extend(single);
        } else {
            mixes += 1;
        }
        if !has_answer {
            watcher.note_ready();
            watcher.tell(guide.draft, None);
        }
    }
    watcher.settle();
    let counted = watcher.counted();
    let start_look = watcher.start_look();
    // The model must agree with what the motors say now, so all looks get the present counts.
    let shift = &watcher.eyes.shift;
    if shift.iter().any(|shift| *shift != 0.0) {
        for pose in &mut watcher.seen.motors {
            pose.iter_mut().zip(shift).for_each(|(at, by)| *at += by);
        }
        (watcher.rest)(Rest::Counted { shift });
    }
    let lanes = watcher.lanes.iter();
    let (views, steady) = lanes
        .map(|lane| (lane.view, Steady::clone(&lane.steady)))
        .unzip();
    Ok(Watched {
        seen: watcher.seen,
        views,
        steady,
        counted,
        start_look,
    })
}
