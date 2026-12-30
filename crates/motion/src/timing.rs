//! Gives a path its timing, with limits on speed, acceleration and jerk (how fast the
//! acceleration changes).
//!
//! The machine comes to rest at each corner of the path, and each straight part uses one
//! smooth curve for all joints, so the machine stays on the checked line.

use crate::curve::Curve;
use mechanism::MotorDrives;
use std::time::Duration;

/// Limits on how fast a motion may change.
#[derive(Clone, Copy, Debug)]
pub struct Pace {
    /// Motor radians per second, per second squared and per second cubed.
    pub speed: f64,
    pub acceleration: f64,
    pub jerk: f64,
}

impl Default for Pace {
    fn default() -> Self {
        Self {
            speed: 0.8,
            acceleration: 2.0,
            jerk: 12.0,
        }
    }
}

/// A path with its timing: where each joint is at each moment.
#[derive(Clone, Debug)]
pub struct Trajectory {
    parts: Vec<Part>,
}

/// One stretch of a motion and the time that it takes.
#[derive(Clone, Debug)]
struct Part {
    way: Way,
    seconds: f64,
}

/// The line that a stretch follows.
#[derive(Clone, Debug)]
enum Way {
    Straight { from: Vec<f64>, to: Vec<f64> },
    Curve(Curve),
}

impl Way {
    /// Joint positions at a share of the way, from 0 to 1.
    fn at(&self, share: f64) -> Vec<f64> {
        match self {
            Self::Straight { from, to } => {
                let pairs = from.iter().zip(to);
                pairs.map(|(a, b)| a + (b - a) * share).collect()
            }
            Self::Curve(curve) => curve.at(share),
        }
    }
}

impl Trajectory {
    /// The pace holds for the numbers of the path themselves.
    pub fn new(path: &[Vec<f64>], pace: &Pace) -> Self {
        Self::through(path, pace, &largest)
    }

    /// The pace holds for every motor, whatever the joint units are.
    pub fn of_motors(path: &[Vec<f64>], pace: &Pace, drives: &MotorDrives) -> Self {
        Self::through(path, pace, &|change| drives.motor_span(change))
    }

    /// Builds a motion with a rest at each point. `span` gives the largest movement (of
    /// any joint or motor) for one change between two poses.
    fn through(path: &[Vec<f64>], pace: &Pace, span: &dyn Fn(&[f64]) -> f64) -> Self {
        let parts = path.windows(2).map(|pair| {
            let moves: Vec<f64> = pair[0].iter().zip(&pair[1]).map(|(a, b)| b - a).collect();
            Part {
                way: Way::Straight {
                    from: pair[0].clone(),
                    to: pair[1].clone(),
                },
                seconds: duration(span(&moves), pace),
            }
        });
        Self {
            parts: parts.collect(),
        }
    }

    /// One smooth motion near all points, without a rest between them. It takes at
    /// least `seconds`, and longer when the pace asks for it.
    pub fn along(points: &[Vec<f64>], seconds: f64, pace: &Pace) -> Self {
        Self::near(points, seconds, pace, &largest)
    }

    /// `along`, with the pace held for every motor.
    pub fn along_motors(
        points: &[Vec<f64>],
        seconds: f64,
        pace: &Pace,
        drives: &MotorDrives,
    ) -> Self {
        Self::near(points, seconds, pace, &|change| drives.motor_span(change))
    }

    /// Builds one smooth motion along a curve near the points, slow enough for `pace`.
    fn near(points: &[Vec<f64>], seconds: f64, pace: &Pace, span: &dyn Fn(&[f64]) -> f64) -> Self {
        let way = Way::Curve(Curve::near(points));
        // The speed, acceleration and jerk of a one-second version show how long the
        // motion must take.
        const LOOKS: usize = 2000;
        let step = 1.0 / LOOKS as f64;
        let looks: Vec<Vec<f64>> = (0..=LOOKS)
            .map(|look| way.at(smooth(look as f64 * step)))
            .collect();
        let [speed, acceleration, jerk] = largest_changes(&looks, step, span);
        let needed = (speed / pace.speed)
            .max((acceleration / pace.acceleration).sqrt())
            .max((jerk / pace.jerk).cbrt());
        const SPARE: f64 = 1.03;
        Self {
            parts: vec![Part {
                way,
                seconds: seconds.max(SPARE * needed).max(1e-3),
            }],
        }
    }

    /// Joint positions at `count` times, spread evenly from start to end.
    pub fn samples(&self, count: usize) -> Vec<Vec<f64>> {
        let last = count.max(2) - 1;
        (0..=last)
            .map(|index| self.at(self.duration().mul_f64(index as f64 / last as f64)))
            .collect()
    }

    /// Returns the time that the whole motion takes.
    pub fn duration(&self) -> Duration {
        Duration::from_secs_f64(self.parts.iter().map(|part| part.seconds).sum())
    }

    /// Joint positions at a time since the start. The end pose holds afterward.
    pub fn at(&self, time: Duration) -> Vec<f64> {
        let mut left = time.as_secs_f64();
        for part in &self.parts {
            if left < part.seconds {
                return part.way.at(smooth(left / part.seconds));
            }
            left -= part.seconds;
        }
        self.parts.last().map_or(vec![], |part| part.way.at(1.0))
    }
}

/// Returns the largest absolute value of the changes.
fn largest(change: &[f64]) -> f64 {
    change.iter().fold(0.0, |most, value| most.max(value.abs()))
}

/// The largest first, second and third derivative of any mover.
fn largest_changes(looks: &[Vec<f64>], step: f64, span: &dyn Fn(&[f64]) -> f64) -> [f64; 3] {
    let mut values = looks.to_vec();
    [(); 3].map(|()| {
        values = values
            .windows(2)
            .map(|pair| {
                let changes = pair[0].iter().zip(&pair[1]);
                changes.map(|(a, b)| (b - a) / step).collect()
            })
            .collect();
        values
            .iter()
            .fold(0.0_f64, |most, change| most.max(span(change)))
    })
}

/// Maps 0..1 to 0..1 with no speed and no acceleration at either end. For a move of
/// length one in one second, the highest speed is 35/16, the highest acceleration 7.51
/// and the highest jerk 52.5.
fn smooth(t: f64) -> f64 {
    t.powi(4) * (35.0 - 84.0 * t + 70.0 * t * t - 20.0 * t.powi(3))
}

/// Returns the shortest time, in seconds, for a straight move of `length` that stays
/// within all three limits of `pace`.
fn duration(length: f64, pace: &Pace) -> f64 {
    let by_speed = length * 35.0 / 16.0 / pace.speed;
    let by_acceleration = (length * 7.514 / pace.acceleration).sqrt();
    let by_jerk = (length * 52.5 / pace.jerk).cbrt();
    by_speed.max(by_acceleration).max(by_jerk)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Differences between close samples stand in for the derivatives.
    #[test]
    fn speed_acceleration_and_jerk_stay_inside_the_limits() {
        let pace = Pace::default();
        for length in [0.01, 0.2, 1.0, 3.0] {
            let path = vec![vec![0.0, 0.0], vec![length, -0.5 * length], vec![0.0, 0.0]];
            let trajectory = Trajectory::new(&path, &pace);
            let step = 1e-3;
            let count = (trajectory.duration().as_secs_f64() / step) as usize;
            let samples: Vec<f64> = (0..count)
                .map(|i| trajectory.at(Duration::from_secs_f64(i as f64 * step))[0])
                .collect();
            let slope = |values: &[f64]| -> Vec<f64> {
                values
                    .windows(2)
                    .map(|pair| (pair[1] - pair[0]) / step)
                    .collect()
            };
            let largest = |values: &[f64]| values.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
            let speed = slope(&samples);
            let acceleration = slope(&speed);
            let jerk = slope(&acceleration);
            assert!(largest(&speed) <= pace.speed * 1.001);
            assert!(largest(&acceleration) <= pace.acceleration * 1.005);
            assert!(largest(&jerk) <= pace.jerk * 1.05, "{}", largest(&jerk));
        }
    }

    #[test]
    fn a_shown_path_keeps_the_limits_and_its_own_time() {
        let pace = Pace::default();
        let points: Vec<Vec<f64>> = (0..60)
            .map(|i| f64::from(i) * 0.1)
            .map(|t| vec![(0.9 * t).sin(), 0.4 * (2.1 * t).cos()])
            .collect();
        for seconds in [0.1, 30.0] {
            let trajectory = Trajectory::along(&points, seconds, &pace);
            let time = trajectory.duration().as_secs_f64();
            println!("asked {seconds} s, takes {time:.1} s");
            assert!(time >= seconds && time < 30.1);
            let count = 20_000;
            let looks = trajectory.samples(count);
            let changes = largest_changes(&looks, time / (count - 1) as f64, &largest);
            assert!(changes[0] <= pace.speed * 1.01, "{changes:?}");
            assert!(changes[1] <= pace.acceleration * 1.01, "{changes:?}");
            assert!(changes[2] <= pace.jerk * 1.05, "{changes:?}");
            for point in &points {
                let near = looks.iter().map(|look| {
                    let away = look.iter().zip(point).map(|(a, b)| (a - b).powi(2));
                    away.sum::<f64>().sqrt()
                });
                assert!(near.fold(f64::INFINITY, f64::min) < 0.03);
            }
        }
    }

    #[test]
    fn the_end_pose_is_reached_and_held() {
        let path = vec![vec![0.0], vec![1.0]];
        let trajectory = Trajectory::new(&path, &Pace::default());
        assert_eq!(trajectory.at(trajectory.duration() * 2), vec![1.0]);
    }
}
