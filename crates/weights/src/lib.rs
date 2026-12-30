//! How the weight of a learned machine is spread over its parts, found from what the motors
//! report. No sensor is added.
//!
//! The torque that a motor needs against gravity is linear in the mass of each part and in its
//! mass times the place of its center. `solve` finds the combinations of these that the
//! readings can tell, with their uncertainty. `measure` takes the readings joint by joint,
//! from the last joint to the base, and gives a result for each part as it goes.

mod error;
mod estimated;
mod fit;
mod gravity;
mod holding;
mod middle;
mod moves;
mod moving;
mod plan;
mod runner;
mod samples;
mod segments;
mod weights;

pub use error::Error;
pub use estimated::PartWeight;
pub use fit::solve;
pub use gravity::Gravity;
pub use moves::{Limits, Route};
pub use plan::{JointPlan, Plan, PlanSettings, plan};
pub use runner::{Event, MeasureSettings, Outcome, Way, measure};
pub use samples::{KnownWeight, Reading, Sample, Setup, Up};
pub use segments::{Difference, Segment, differences};
pub use weights::{Combination, Estimate, Scale, Term, Weights};
