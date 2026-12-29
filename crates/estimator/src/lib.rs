//! Learns a mechanism from tracked points and motor positions. The camera's lens
//! and place are unknowns in the same fit.

mod agreement;
mod align;
mod answer;
mod axis_start;
mod cameras;
mod coupled;
mod drives;
mod evidence;
mod far_view;
mod front;
mod gears;
mod init;
mod kinds;
mod merge;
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
mod second_part;
mod separate;
mod solver;
mod straight;
mod structure;
mod upright;

pub use answer::{FitError, examine, fit, refine};
pub use drives::Share;
pub use model::Fit;
pub use next_pose::{NextPose, best_next};
pub use observations::{Observations, Track};
pub use relocate::{Sighting, relocate};
pub use result::to_mechanism;
pub use screw::Screw;
pub use structure::{Structure, find_structure};
