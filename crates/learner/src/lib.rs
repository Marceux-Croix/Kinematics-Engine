//! Moves an unknown arm in small steps, looks while it is still, and learns it.
//! It reaches the arm only through the `device` interfaces.

mod again;
mod by_itself;
mod doubts;
mod draft;
mod explore;
mod firm_places;
mod free_way;
mod homing;
mod lane;
mod look;
mod look_again;
mod one_joint;
mod pairs;
mod places;
mod probe;
mod rest;
mod routine;
mod start_look;
mod step_check;
mod usual_error;
mod watcher;
mod wider;
mod within;

pub use again::{Earlier, watch_again};
pub use draft::Draft;
pub use explore::{Explorer, InformedExplorer};
pub use homing::Counted;
pub use lane::SendTracker;
pub use look::LearnError;
pub use look_again::{find_camera, is_bumped, is_bumped_at_rest};
pub use one_joint::JointExplorer;
pub use probe::{End, Open, ProbePlan, Prober};
pub use rest::Rest;
pub use routine::{Plan, Tools, Watched, watch_arm};
pub use start_look::{Finding, Found, StartLook};
pub use usual_error::{usual_error, usual_error_at};
