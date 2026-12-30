//! Collects gentle contacts of the machine's tip with one flat surface, such as the table that the
//! machine stands on. The estimator uses them to make the learned model more exact.
//!
//! What goes in: the learned model, the motors, and an `Allowance` from the caller. Without the
//! allowance nothing moves. What comes out: the motor positions at each contact as a
//! `TouchedSurface`, and a reason for each contact that failed.
//!
//! The steps:
//!
//! - `far_end` finds the spot that touches.
//! - `uncertainty` says how wrong the model can be. Every free move keeps more space than that.
//! - `plan` chooses positions above the surface: apart from each other, with the arm coming from
//!   different directions, and so that they tell the most about the axes (`worth`).
//! - `travel` moves the machine there and stops it when something holds it.
//! - `descent` lowers the tip slowly until `feel` says that something pushes back.
//! - `runner` does this for each position and collects the result.
//!
//! No sensor is needed. A motor feels a contact because it lags behind its goal, or because its
//! load rises.

mod allowance;
mod descent;
mod error;
mod far_end;
mod feel;
mod machine;
mod motors;
mod plan;
mod ready;
mod report;
mod runner;
mod travel;
mod uncertainty;
mod worth;

pub use allowance::Allowance;
pub use error::TouchError;
pub use far_end::far_end;
pub use ready::tip_link;
pub use report::{Contact, Failed, Problem, Report};
pub use runner::Toucher;
pub use uncertainty::{size, tip_uncertainty};
