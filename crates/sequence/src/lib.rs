//! Programmed motion: a file of steps, and the plan that carries it out.

mod demonstration;
mod file;
mod plan;

pub use demonstration::{Recording, thin_out};
pub use file::{Action, FormatError, Sequence, Step, TipTarget, fingerprint, from_json, to_json};
pub use plan::{Leg, Move, Problem, Stage, plan};
