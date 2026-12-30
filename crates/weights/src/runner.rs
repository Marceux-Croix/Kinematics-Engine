//! The measurement joint by joint, from the last joint to the base, with a result after each.
//!
//! After each joint, all readings so far are solved together. That is the same as a solution
//! of the new segment with the farther ones known and their uncertainties carried along. The
//! entry of a segment is made at its own step. At the end the solution of all readings, which
//! also has what the joints nearer the base tell, is compared with these entries.

use crate::{
    Difference, Error, Gravity, KnownWeight, Limits, Plan, Reading, Route, Sample, Segment, Setup,
    Weights, holding, moves::Mover, moving, plan::Kinematics, segments, solve,
};
use device::{MotorBus, MotorId};
use std::time::Duration;

/// How the torque is read.
#[derive(Clone, Debug, PartialEq)]
pub enum Way {
    /// The load while the joint holds still.
    Holding,
    /// The electrical power while the joint lifts and lowers its part.
    Moving {
        /// Radians on each side of the position.
        arc: f64,
        /// Radians per second. Two or more let the heat fall out.
        speeds: Vec<f64>,
        /// Times that each speed runs.
        repeats: usize,
    },
}

#[derive(Clone, Debug)]
pub struct MeasureSettings {
    pub way: Way,
    /// The most speed and torque that the measurement may use.
    pub limits: Limits,
    /// Positions of each joint that are read again with the known weight.
    pub weighted_positions: usize,
}

impl MeasureSettings {
    pub fn holding(limits: Limits) -> Self {
        Self {
            way: Way::Holding,
            limits,
            weighted_positions: 5,
        }
    }

    pub fn moving(limits: Limits) -> Self {
        Self {
            way: Way::Moving {
                arc: 0.2,
                speeds: vec![0.2, 0.6],
                repeats: 2,
            },
            ..Self::holding(limits)
        }
    }
}

/// What the runner tells while it works.
#[derive(Debug)]
pub enum Event<'a> {
    /// Put the known weight on (`true`) or take it off. The runner goes on when the call
    /// returns.
    Fasten(&'a KnownWeight, bool),
    /// The measurement of this motor's joint begins.
    Joint(usize),
    /// One position of a joint was read.
    Progress {
        motor: usize,
        done: usize,
        of: usize,
        weighted: bool,
    },
    /// A joint is done: the entry for the segment that it added.
    Segment(&'a Segment),
}

/// All that a measurement gives.
#[derive(Debug)]
pub struct Outcome {
    pub samples: Vec<Sample>,
    /// One entry for each segment, the farthest first. Neighbors that cannot be told apart
    /// share one.
    pub segments: Vec<Segment>,
    /// The solution of all readings together.
    pub weights: Weights,
    /// Where `weights` and the entries differ by more than their uncertainty.
    pub differences: Vec<Difference>,
}

/// Runs the plan. `wait` lets time pass, `route` finds the free way between two sets of joint
/// positions, and `event` receives the progress.
///
/// Fails with `Error::NothingReported` when the motors report nothing that the way needs.
pub fn measure(
    bus: &mut dyn MotorBus,
    wait: &mut dyn FnMut(Duration),
    setup: &Setup,
    plan: &Plan,
    settings: &MeasureSettings,
    route: &Route,
    event: &mut dyn FnMut(Event),
) -> Result<Outcome, Error> {
    let gravity = Gravity::new(setup.mechanism)?;
    let ids: Vec<MotorId> = setup
        .mechanism
        .actuators
        .iter()
        .map(|a| MotorId(a.address.0.clone()))
        .collect();
    for joint in plan.joints.iter().filter(|j| !j.positions.is_empty()) {
        let state = bus.read(ids.get(joint.motor).ok_or(Error::Mismatch)?)?;
        let reported = match settings.way {
            Way::Holding => state.load.is_some(),
            Way::Moving { .. } => state.power_watts.is_some(),
        };
        if !reported {
            return Err(Error::NothingReported);
        }
    }
    let mut mover = Mover {
        bus,
        wait,
        ids,
        limits: settings.limits,
        kinematics: Kinematics::new(&gravity),
        route,
    };
    let home = mover.positions()?;
    let mut samples = vec![];
    // The weight goes on once, for a pass over some positions of every joint.
    let weight = setup.weight.filter(|_| settings.way == Way::Holding);
    if let Some(weight) = weight {
        event(Event::Fasten(&weight, true));
        for joint in &plan.joints {
            let count = settings.weighted_positions.min(joint.positions.len());
            let positions = &joint.positions[..count];
            read_joint(
                &mut mover,
                joint.motor,
                positions,
                &home,
                settings,
                true,
                &mut samples,
                event,
            )?;
        }
        event(Event::Fasten(&weight, false));
    }

    let added = segments::order(&gravity);
    let mut entries: Vec<Segment> = vec![];
    let mut measured = vec![];
    for joint in &plan.joints {
        let motor = joint.motor;
        let before = samples.len();
        event(Event::Joint(motor));
        read_joint(
            &mut mover,
            motor,
            &joint.positions,
            &home,
            settings,
            false,
            &mut samples,
            event,
        )?;
        let links = added
            .iter()
            .find(|a| a.0 == motor)
            .map(|a| a.1.clone())
            .unwrap_or_default();
        let number = mechanism::JointId(gravity.joints_of(motor)[0].0);
        if links.is_empty() {
            measured.push(motor);
            continue;
        }
        let entry = if samples.len() == before {
            let why = joint
                .skipped
                .as_deref()
                .unwrap_or("no planned position could be reached");
            segments::unmeasured(number, links, why)
        } else {
            measured.push(motor);
            let so_far: Vec<Sample> = samples
                .iter()
                .filter(|s| measured.contains(&s.motor))
                .cloned()
                .collect();
            let weights = solve(setup, &so_far)?;
            let entry = segments::segment(&weights, vec![number], links);
            // Two neighbors of which neither tells anything alone share one entry. A farther
            // entry that tells values is kept as it is.
            match entries.last() {
                Some(far) if entry.is_empty() && far.is_empty() => {
                    let joints = [far.joints.clone(), entry.joints].concat();
                    let links = [far.links.clone(), entry.links].concat();
                    entries.pop();
                    segments::segment(&weights, joints, links)
                }
                _ => entry,
            }
        };
        event(Event::Segment(&entry));
        entries.push(entry);
    }
    mover.all(&home, &home)?;
    let weights = solve(setup, &samples)?;
    let differences = segments::differences(&entries, &weights);
    Ok(Outcome {
        samples,
        segments: entries,
        weights,
        differences,
    })
}

/// Reads one motor in each of its positions.
#[allow(clippy::too_many_arguments)]
fn read_joint(
    mover: &mut Mover,
    motor: usize,
    positions: &[Vec<f64>],
    home: &[f64],
    settings: &MeasureSettings,
    weighted: bool,
    samples: &mut Vec<Sample>,
    event: &mut dyn FnMut(Event),
) -> Result<(), Error> {
    for (done, position) in positions.iter().enumerate() {
        // A position that has no allowed way to it is left out.
        if !mover.all(position, home)? {
            continue;
        }
        let stands = mover.positions()?;
        let joints = mover.kinematics.joints(&stands);
        let (reading, deviation) = match &settings.way {
            Way::Holding => {
                let (load, deviation) = holding::hold(mover, motor)?;
                (Reading::Load(load), deviation)
            }
            Way::Moving {
                arc,
                speeds,
                repeats,
            } => {
                let (torque, deviation) = moving::lift(mover, motor, *arc, speeds, *repeats)?;
                (Reading::Torque(torque), deviation)
            }
        };
        samples.push(Sample {
            joints,
            motor,
            reading,
            deviation,
            weighted,
        });
        event(Event::Progress {
            motor,
            done: done + 1,
            of: positions.len(),
            weighted,
        });
    }
    Ok(())
}
