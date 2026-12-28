//! Gives a path its timing, with limits on speed, acceleration and jerk.
//!
//! The arm comes to rest at each corner of the path, and each straight part uses
//! one smooth curve for all joints, so the arm stays on the checked line.

use std::time::Duration;

#[derive(Clone, Copy, Debug)]
pub struct Pace {
    /// Radians per second, per second squared and per second cubed.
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

#[derive(Clone, Debug)]
pub struct Trajectory {
    parts: Vec<Part>,
}

#[derive(Clone, Debug)]
struct Part {
    from: Vec<f64>,
    to: Vec<f64>,
    seconds: f64,
}

impl Trajectory {
    pub fn new(path: &[Vec<f64>], pace: &Pace) -> Self {
        let parts = path.windows(2).map(|pair| {
            let moves = pair[0].iter().zip(&pair[1]).map(|(a, b)| (a - b).abs());
            Part {
                from: pair[0].clone(),
                to: pair[1].clone(),
                seconds: duration(moves.fold(0.0, f64::max), pace),
            }
        });
        Self {
            parts: parts.collect(),
        }
    }

    pub fn duration(&self) -> Duration {
        Duration::from_secs_f64(self.parts.iter().map(|part| part.seconds).sum())
    }

    /// Joint positions at a time since the start. The end pose holds afterward.
    pub fn at(&self, time: Duration) -> Vec<f64> {
        let mut left = time.as_secs_f64();
        for part in &self.parts {
            if left < part.seconds {
                let share = smooth(left / part.seconds);
                let pairs = part.from.iter().zip(&part.to);
                return pairs.map(|(a, b)| a + (b - a) * share).collect();
            }
            left -= part.seconds;
        }
        self.parts.last().map_or(vec![], |part| part.to.clone())
    }
}

/// From 0 to 1 with no speed and no acceleration at either end. Its highest
/// speed is 35/16, acceleration 7.51 and jerk 52.5, for a move of one in one
/// second.
fn smooth(t: f64) -> f64 {
    t.powi(4) * (35.0 - 84.0 * t + 70.0 * t * t - 20.0 * t.powi(3))
}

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
    fn the_end_pose_is_reached_and_held() {
        let path = vec![vec![0.0], vec![1.0]];
        let trajectory = Trajectory::new(&path, &Pace::default());
        assert_eq!(trajectory.at(trajectory.duration() * 2), vec![1.0]);
    }
}
