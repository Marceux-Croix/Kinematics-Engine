//! A torque from the electrical power while one joint lifts and lowers its part.
//!
//! Half the difference of the power up and down holds the work against gravity, which grows
//! with the speed. It can also hold a part of the heat: a servo draws more current with
//! friction on top of the weight than with friction taken from it. That part does not depend
//! on the speed. So the joint runs at two or more speeds, and the torque is the growth of the
//! half difference with the speed. Heat that is the same both ways, and friction, fall out.

use crate::{Error, moves::Mover, moves::STEP};

/// The power and speed of one direction.
struct Sweep {
    power: f64,
    variance: f64,
    speed: f64,
}

/// The torque against gravity of one motor where it stands, and its deviation.
pub(crate) fn lift(
    mover: &mut Mover,
    motor: usize,
    arc: f64,
    speeds: &[f64],
    repeats: usize,
) -> Result<(f64, f64), Error> {
    let at = mover.position(motor)?;
    let mut points = vec![];
    for &speed in speeds {
        let speed = speed.min(mover.limits.speed);
        let (mut half, mut variance, mut turned) = (0.0, 0.0, 0.0);
        for _ in 0..repeats {
            mover.one(motor, at - arc)?;
            let up = sweep(mover, motor, at, arc, speed)?;
            let down = sweep(mover, motor, at, -arc, speed)?;
            half += (up.power - down.power) / 2.0;
            variance += (up.variance + down.variance) / 4.0;
            turned += (up.speed - down.speed) / 2.0;
        }
        let n = repeats as f64;
        points.push((turned / n, half / n, variance / (n * n)));
    }
    mover.one(motor, at)?;
    Ok(slope(&points))
}

/// Runs from where the motor is to `at + arc` and reads the power in the middle of the way,
/// where the speed is steady.
fn sweep(mover: &mut Mover, motor: usize, at: f64, arc: f64, speed: f64) -> Result<Sweep, Error> {
    let goal = at + arc;
    // The motor slows down near its goal, so it is read only inside this distance.
    let window = 0.6 * arc.abs();
    mover.send(motor, goal, speed)?;
    let mut read = vec![];
    let steps = ((2.0 * arc.abs() / speed * 2.0 + 3.0) / STEP.as_secs_f64()) as usize;
    for _ in 0..steps {
        mover.pause(STEP);
        let state = mover.read(motor)?;
        let missing = |what| Error::Missing(mover.ids[motor].0.clone(), what);
        let position = state.position.ok_or_else(|| missing("position"))?;
        if (position - at).abs() <= window {
            let power = state.power_watts.ok_or_else(|| missing("power"))?;
            read.push((state.time.as_secs_f64(), position, power));
        }
        if (position - goal).abs() < 0.004 {
            break;
        }
    }
    let n = read.len();
    if n < 3 {
        return Err(Error::Stalled(mover.ids[motor].0.clone()));
    }
    let power = read.iter().map(|r| r.2).sum::<f64>() / n as f64;
    let squares: f64 = read.iter().map(|r| (r.2 - power).powi(2)).sum();
    Ok(Sweep {
        power,
        variance: squares / (n * (n - 1)) as f64,
        speed: (read[n - 1].1 - read[0].1) / (read[n - 1].0 - read[0].0),
    })
}

/// The growth of the half difference with the speed, from points of speed, value and
/// variance. With one point, the line goes through zero.
fn slope(points: &[(f64, f64, f64)]) -> (f64, f64) {
    if let [(speed, value, variance)] = points {
        return (value / speed, variance.sqrt() / speed);
    }
    let n = points.len() as f64;
    let mean = points.iter().map(|p| p.0).sum::<f64>() / n;
    let spread: f64 = points.iter().map(|p| (p.0 - mean).powi(2)).sum();
    let value = points.iter().map(|p| (p.0 - mean) * p.1).sum::<f64>() / spread;
    let variance: f64 = points
        .iter()
        .map(|p| (p.0 - mean).powi(2) * p.2)
        .sum::<f64>()
        / (spread * spread);
    (value, variance.sqrt())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_heat_that_does_not_grow_with_the_speed_falls_out() {
        let points = [(0.2, 3.0 * 0.2 + 0.5, 0.0), (0.6, 3.0 * 0.6 + 0.5, 0.0)];
        assert!((slope(&points).0 - 3.0).abs() < 1e-12);
        assert!((slope(&[(0.5, 1.5, 0.01)]).0 - 3.0).abs() < 1e-12);
    }
}
