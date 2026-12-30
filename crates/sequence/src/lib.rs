//! Programmed motion: a sequence (a file of steps that the arm carries out in order), steps that a
//! person showed by hand, and the plan that carries a sequence out.
//!
//! A pose is one position for each motor or joint. A tip is the end of a chain of parts, such as
//! the end of the arm.

mod demonstration;
mod file;
mod plan;

pub use demonstration::{Recording, thin_out};
pub use file::{Action, FormatError, Sequence, Step, TipTarget, fingerprint, from_json, to_json};
pub use plan::{Leg, Move, Problem, Stage, plan};
