//! The number of steps that make one turn of an open-loop stepper.

use std::{fmt, str::FromStr};

/// Full steps of the motor for one turn, times the microsteps that are set on its driver. No motion
/// controller can tell it, and with a wrong number the motor turns at the wrong speed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StepsPerTurn(u32);

/// The coarsest usual motors have 7.5 degrees for each full step.
const FEWEST: u32 = 48;
/// 400 full steps with 256 microsteps, the finest that usual drivers have.
const MOST: u32 = 102_400;

impl StepsPerTurn {
    /// Fails for a number that no usual motor and driver have.
    pub fn new(steps: u32) -> Result<Self, ImpossibleSteps> {
        let is_possible = (FEWEST..=MOST).contains(&steps);
        is_possible.then_some(Self(steps)).ok_or(ImpossibleSteps)
    }

    pub(crate) fn get(self) -> f64 {
        f64::from(self.0)
    }
}

impl FromStr for StepsPerTurn {
    type Err = ImpossibleSteps;

    fn from_str(text: &str) -> Result<Self, ImpossibleSteps> {
        Self::new(text.parse().map_err(|_| ImpossibleSteps)?)
    }
}

/// The number cannot be right.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImpossibleSteps;

impl fmt::Display for ImpossibleSteps {
    fn fmt(&self, formatter: &mut fmt::Formatter) -> fmt::Result {
        write!(
            formatter,
            "the steps for one turn must be a whole number from {FEWEST} to {MOST}: the full steps \
             of the motor (usually 200) times the microsteps of its driver"
        )
    }
}

impl std::error::Error for ImpossibleSteps {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers_that_no_motor_has_are_refused() {
        for text in ["0", "16", "-200", "200.5", "1000000", "", "200x16", "NaN"] {
            assert_eq!(text.parse::<StepsPerTurn>(), Err(ImpossibleSteps), "{text}");
        }
        for text in ["200", "400", "3200", "51200"] {
            assert!(text.parse::<StepsPerTurn>().is_ok(), "{text}");
        }
    }
}
