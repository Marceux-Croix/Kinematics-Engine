//! Learns a mechanism from tracked points and motor positions. The camera's lens
//! and place are unknowns in the same fit.

mod agreement;
mod align;
mod gears;
mod init;
mod mirror;
mod model;
mod observations;
mod order;
mod residuals;
mod result;
mod screw;
mod solver;
mod structure;

pub use init::{FitError, fit};
pub use model::Fit;
pub use observations::{Observations, Track};
pub use result::to_mechanism;
pub use screw::Screw;
pub use structure::{Structure, find_structure};
