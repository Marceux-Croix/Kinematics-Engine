//! Feels a contact from what the motors report while the tip goes down slowly.
//!
//! A push from below holds the motors back, each in proportion to how far it moves the tip. So each
//! motor lags behind its goal by more than before, and its load changes. The reference is what the
//! motors reported a little higher up: friction and weight are already in it, and the load of the
//! weight changes only slowly on the way down. It is a place and not a time, because near the end
//! of its reach a machine lowers its tip very slowly.

use std::collections::VecDeque;

/// The sum of the lags along the proportion of a push, in radians, that counts as contact. It is
/// larger than what the friction of one motor can add when that motor turns around.
const LAG: f64 = 0.012;
/// The same for the loads, as a share of the rated torque. Cheap load readings change by about half
/// of this when a motor turns around.
const LOAD: f64 = 0.1;
/// A sample is kept each time that the goals went this far (radians) in the proportion of a push.
const EACH: f64 = 0.0007;
/// Samples in the reference, and samples from its start until now. A contact must be felt before it
/// gets into the reference: the goals then went 0.035 radians, which is more than twice `LAG`.
const REFERENCE: usize = 25;
const MEMORY: usize = 75;
/// Samples that are needed before anything can be felt.
const FEWEST: usize = 30;
/// Cycles in a row in which a contact must be felt.
const CYCLES: usize = 3;
/// The least part of the change that must follow the proportion of a push on the tip. A push on
/// another part turns the motors in another proportion.
const ALIKE: f64 = 0.6;
/// A push in another proportion counts from this many times the limit on. When several motors turn
/// around at once, their friction alone can reach twice the limit.
const OTHER: f64 = 3.0;

/// What all motors report at one time.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Sample {
    pub positions: Vec<f64>,
    pub goals: Vec<f64>,
    /// Loads as a share of the rated torque. Empty when some motor reports none.
    pub loads: Vec<f64>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Felt {
    Nothing,
    /// Something pushes on the tip.
    Tip,
    /// Something pushes on another part.
    OtherPart,
}

/// The last samples, as pushes, and the count of cycles with contact.
#[derive(Default)]
pub(crate) struct Feel {
    memory: VecDeque<[Vec<f64>; 2]>,
    /// The goals at the last sample that was kept.
    goals: Vec<f64>,
    held: usize,
}

/// Returns the lags and the loads of a sample, with the sign of a push on the motors.
fn pushes(sample: &Sample) -> [Vec<f64>; 2] {
    let both = sample.positions.iter().zip(&sample.goals);
    [
        both.map(|(position, goal)| position - goal).collect(),
        sample.loads.iter().map(|load| -load).collect(),
    ]
}

impl Feel {
    /// Takes the sample of one cycle and says what it shows. `rise` holds how far the tip rises for
    /// each radian of each motor.
    pub fn feel(&mut self, sample: &Sample, rise: &[f64]) -> Felt {
        let now = pushes(sample);
        let went = sample.goals.iter().zip(&self.goals).map(|(a, b)| a - b);
        let went: f64 = went.zip(rise).map(|(way, rise)| way * rise).sum();
        if self.goals.is_empty() || went.abs() > EACH * norm(rise) {
            self.memory.push_back(now.clone());
            self.goals.clone_from(&sample.goals);
        }
        if self.memory.len() > MEMORY {
            self.memory.pop_front();
        }
        if self.memory.len() < FEWEST {
            return Felt::Nothing;
        }
        let [lags, loads] = [(0, LAG), (1, LOAD)].map(|(sense, limit)| {
            let change = self.change(sense, &now[sense]);
            judge(&change, rise, limit)
        });
        let felt = match (lags, loads) {
            (Felt::Nothing, other) | (other, Felt::Nothing) => other,
            (Felt::Tip, _) | (_, Felt::Tip) => Felt::Tip,
            _ => Felt::OtherPart,
        };
        self.held = if felt == Felt::Nothing {
            0
        } else {
            self.held + 1
        };
        if self.held < CYCLES {
            Felt::Nothing
        } else {
            felt
        }
    }

    /// Returns how one kind of push differs from the reference. Empty when it is not reported.
    fn change(&self, sense: usize, now: &[f64]) -> Vec<f64> {
        let count = REFERENCE.min(self.memory.len() / 2);
        let usual = |motor: usize| {
            let old = self.memory.iter().take(count);
            old.filter_map(|pushes| pushes[sense].get(motor))
                .sum::<f64>()
                / count as f64
        };
        let motors = now.iter().enumerate();
        motors.map(|(motor, push)| push - usual(motor)).collect()
    }
}

/// Says what a change of the pushes means.
fn judge(change: &[f64], rise: &[f64], limit: f64) -> Felt {
    let along: f64 = change.iter().zip(rise).map(|(a, b)| a * b).sum();
    let along = along / norm(rise).max(1e-12);
    let is_alike = along > ALIKE * norm(change);
    if along > limit && is_alike {
        Felt::Tip
    } else if norm(change) > OTHER * limit && !is_alike {
        Felt::OtherPart
    } else {
        Felt::Nothing
    }
}

fn norm(values: &[f64]) -> f64 {
    values.iter().map(|value| value * value).sum::<f64>().sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    const RISE: [f64; 3] = [0.0, 0.3, -0.2];

    /// A sample in cycle `cycle` of a way down.
    fn sample(cycle: usize, lags: [f64; 3], loads: Option<[f64; 3]>) -> Sample {
        let goals = RISE.map(|rise| -0.003 * rise * cycle as f64);
        Sample {
            positions: goals
                .iter()
                .zip(lags)
                .map(|(goal, lag)| goal + lag)
                .collect(),
            goals: goals.to_vec(),
            loads: loads.map_or(vec![], |loads| loads.to_vec()),
        }
    }

    /// Feels the same sample a few times after a reference with some friction and weight.
    fn feel(lags: [f64; 3], loads: Option<[f64; 3]>) -> Felt {
        let mut feel = Feel::default();
        for cycle in 0..MEMORY {
            let usual = sample(cycle, [0.0, 0.004, -0.004], loads.map(|_| [0.0, 0.3, 0.1]));
            assert_eq!(feel.feel(&usual, &RISE), Felt::Nothing);
        }
        let mut last = Felt::Nothing;
        for cycle in 0..CYCLES {
            assert_eq!(last, Felt::Nothing, "too early in cycle {cycle}");
            last = feel.feel(&sample(MEMORY + cycle, lags, loads), &RISE);
        }
        last
    }

    #[test]
    fn friction_that_turns_around_is_no_contact() {
        assert_eq!(feel([0.0, 0.004, -0.004], None), Felt::Nothing);
        assert_eq!(feel([0.0, -0.004, -0.004], None), Felt::Nothing);
    }

    #[test]
    fn a_push_on_the_tip_shows_in_the_lags_or_in_the_loads() {
        assert_eq!(feel([0.0, 0.024, -0.016], None), Felt::Tip);
        assert_eq!(feel([0.0, 0.004, -0.004], Some([0.0, 0.1, 0.2])), Felt::Tip);
    }

    /// The weight of an arm loads the motors in another way at each height.
    #[test]
    fn a_load_that_changes_slowly_is_no_contact() {
        let mut feel = Feel::default();
        for cycle in 0..500 {
            let weight = 0.001 * cycle as f64;
            let now = sample(cycle, [0.0; 3], Some([0.0, -weight, weight]));
            assert_eq!(feel.feel(&now, &RISE), Felt::Nothing, "cycle {cycle}");
        }
    }

    #[test]
    fn a_push_in_another_proportion_is_on_another_part() {
        assert_eq!(feel([0.05, 0.004, -0.004], None), Felt::OtherPart);
        assert_eq!(feel([0.0, 0.04, 0.04], None), Felt::OtherPart);
    }
}
