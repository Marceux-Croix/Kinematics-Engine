//! A reading of the load while one joint holds still.
//!
//! Static friction stays in the load and points the way of the last move. The joint comes to
//! the position from below and then from above, and the middle of the two loads is free of it.

use crate::{Error, moves::Mover, moves::STEP};

/// How far the joint backs off before it comes to the position, in motor radians.
const APPROACH: f64 = 0.08;
/// Readings at rest.
const READS: usize = 40;
/// Least deviation of the middle load: what friction that differs both ways can leave.
const FLOOR: f64 = 0.002;

/// The middle load of one motor where it stands, and its deviation.
pub(crate) fn hold(mover: &mut Mover, motor: usize) -> Result<(f64, f64), Error> {
    let at = mover.position(motor)?;
    let mut means = [0.0; 2];
    let mut variance = 0.0;
    for (mean, side) in means.iter_mut().zip([-APPROACH, APPROACH]) {
        mover.one(motor, at + side)?;
        mover.one(motor, at)?;
        let mut loads = vec![];
        for _ in 0..READS {
            mover.pause(STEP);
            let load = mover.read(motor)?.load;
            let missing = || Error::Missing(mover.ids[motor].0.clone(), "load");
            loads.push(load.ok_or_else(missing)?);
        }
        *mean = loads.iter().sum::<f64>() / READS as f64;
        let squares: f64 = loads.iter().map(|l| (l - *mean).powi(2)).sum();
        variance += squares / (READS * (READS - 1)) as f64;
    }
    let middle = (means[0] + means[1]) / 2.0;
    Ok((middle, (variance / 4.0).sqrt().hypot(FLOOR)))
}
