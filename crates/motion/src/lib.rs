//! Turns a target into joint positions, for any mechanism in the graph.

mod collision;
mod path;
mod reach;
mod target;
mod timing;
mod tip;

pub use collision::{Block, ContactChecker, Surroundings};
pub use path::{NoPath, find_path};
pub use reach::{Reached, reach_point};
pub use target::point_under_pixel;
pub use timing::{Pace, Trajectory};
pub use tip::{Tip, find_tip};
