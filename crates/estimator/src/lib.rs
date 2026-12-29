//! Learns a mechanism from tracked points and motor positions. The camera's lens
//! and place are unknowns in the same fit.

mod agreement;
mod align;
mod cameras;
mod evidence;
mod far_view;
mod front;
mod gears;
mod init;
mod mirror;
mod model;
mod next_pose;
mod observations;
mod order;
mod parallel;
mod path;
mod reassign;
mod relocate;
mod residuals;
mod result;
mod screw;
mod separate;
mod solver;
mod structure;
mod upright;

pub use init::{FitError, examine, fit, refine};
pub use model::Fit;
pub use next_pose::{NextPose, best_next};
pub use observations::{Observations, Track};
pub use relocate::{Sighting, relocate};
pub use result::to_mechanism;
pub use screw::Screw;
pub use structure::{Structure, find_structure};
