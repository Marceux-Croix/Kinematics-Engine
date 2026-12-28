//! Moves an unknown arm in small steps, looks while it is still, and learns it.
//! It reaches the arm only through the `device` interfaces.

mod look;
mod probe;
mod routine;

pub use look::LearnError;
pub use probe::{End, ProbePlan, Prober};
pub use routine::{Plan, watch_arm};
