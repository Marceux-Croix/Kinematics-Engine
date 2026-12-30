//! Lowers the tip slowly until something pushes back, twice, and tells where that was.

use crate::{
    TouchError,
    feel::{Feel, Felt},
    machine::Machine,
    motors::{CYCLE, Motors},
    travel::{Watch, travel},
};

/// Largest speed of a motor on the way down, in radians per second.
const SPEED: f64 = 0.05;
/// The way down ends when the tip can only go at this share of its speed, because then large turns
/// of the motors hardly lower it.
const SLOWEST: f64 = 0.1;
/// Cycles to come to an even speed.
const START: usize = 15;
/// Positions that are averaged at a contact, so that the steps of the encoders matter less.
const AVERAGE: usize = 5;
/// The second touch begins this share of the clearance above the first, and is this much slower.
const AGAIN: f64 = 0.7;
const SLOWER: f64 = 0.5;

/// Where the tip met something.
#[derive(Clone, Debug)]
pub(crate) struct Met {
    pub motors: Vec<f64>,
    /// Height of the tip in the model.
    pub height: f64,
    /// Difference between the heights of the two touches.
    pub repeat: f64,
}

/// How far and how fast the tip goes down.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Way {
    /// Height of the tip in the model at which the way ends.
    pub deepest: f64,
    /// Way back up between the two touches.
    pub clearance: f64,
    /// Space to keep between the surface and all parts but the tip.
    pub room: f64,
    /// Largest speed of the tip, in the length unit of the model for each second.
    pub fall: f64,
    /// Above this height nothing is around the machine.
    pub free: f64,
    /// Largest speed that the caller allows, in radians per second.
    pub speed: f64,
}

/// Touches what is below the tip, from the joint positions `hover`. `None` when nothing is there.
/// At the end the tip is where it met something or as low as it went.
pub(crate) fn touch_twice(
    motors: &mut Motors,
    machine: &Machine,
    hover: &[f64],
    way: Way,
) -> Result<Option<Met>, TouchError> {
    let Some(first) = lower(motors, machine, hover, way)? else {
        return Ok(None);
    };
    let here = machine.joints(&first.motors);
    let Some(above) = machine.raised(&here, AGAIN * way.clearance) else {
        return Ok(Some(first));
    };
    travel(motors, machine, &[here, above.clone()], way.speed)?;
    let slower = Way {
        fall: SLOWER * way.fall,
        speed: SLOWER * way.speed.min(SPEED),
        ..way
    };
    let second = lower(motors, machine, &above, slower)?;
    Ok(second.map(|second| Met {
        repeat: (second.height - first.height).abs(),
        ..second
    }))
}

/// Lowers the tip once.
fn lower(
    motors: &mut Motors,
    machine: &Machine,
    from: &[f64],
    way: Way,
) -> Result<Option<Met>, TouchError> {
    let seconds = CYCLE.as_secs_f64();
    let fastest = way.speed.min(SPEED) * seconds;
    let mut joints = from.to_vec();
    let mut feel = Feel::default();
    let mut watch = Watch::default();
    let mut last: Vec<Vec<f64>> = vec![];
    for cycle in 0.. {
        let by = -way.fall * seconds;
        let Some(next) = machine.raised(&joints, by) else {
            break;
        };
        let turn: Vec<f64> = next.iter().zip(&joints).map(|(a, b)| a - b).collect();
        let share = (fastest / machine.drives.motor_span(&turn).max(1e-12)).min(1.0);
        if share < SLOWEST {
            break;
        }
        let Some(next) = machine.raised(&joints, by * share) else {
            break;
        };
        joints = next;
        let is_low = machine.height(&joints) < way.deepest;
        if is_low || !machine.is_tip_lowest(&joints, way.room, way.free) {
            break;
        }
        let sample = motors.follow(machine.motors(&joints))?;
        last.push(sample.positions.clone());
        if watch.held(&sample).is_some() {
            // Whatever holds a motor this firmly was not felt as a push on the tip.
            motors.stop()?;
            return Err(TouchError::OtherPart);
        }
        if cycle < START {
            continue;
        }
        match feel.feel(&sample, &machine.rise(&sample.positions)) {
            Felt::Nothing => {}
            Felt::OtherPart => {
                motors.stop()?;
                return Err(TouchError::OtherPart);
            }
            Felt::Tip => {
                motors.stop()?;
                let few = &last[last.len().saturating_sub(AVERAGE)..];
                let mean = |motor: usize| {
                    few.iter().map(|positions| positions[motor]).sum::<f64>() / few.len() as f64
                };
                let at: Vec<f64> = (0..sample.positions.len()).map(mean).collect();
                return Ok(Some(Met {
                    height: machine.height(&machine.joints(&at)),
                    motors: at,
                    repeat: 0.0,
                }));
            }
        }
    }
    motors.stop()?;
    Ok(None)
}
