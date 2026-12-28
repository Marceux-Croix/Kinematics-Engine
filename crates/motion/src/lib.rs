//! Turns a target into joint positions, for any mechanism in the graph.

mod reach;
mod target;
mod tip;

pub use reach::{Reached, reach_point};
pub use target::point_under_pixel;
pub use tip::{Tip, find_tip};
