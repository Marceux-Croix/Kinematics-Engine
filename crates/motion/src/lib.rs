//! Motion planning: turns a target into joint positions and a timed, contact-free way
//! there, for any machine graph.

mod collision;
mod cover;
mod curve;
mod path;
mod reach;
mod reach_many;
mod ring_gap;
mod shapes;
mod sighted;
mod target;
mod timing;
mod tip;
mod tip_goal;

pub use collision::{Block, ContactChecker, Surroundings};
pub use path::{NoPath, find_path};
pub use reach::{Reached, reach_point, reach_point_where, tip_step};
pub use reach_many::{ReachedMany, reach_points};
pub use sighted::{Sighted, Sighting, sight_tip};
pub use target::point_under_pixel;
pub use timing::{Pace, Trajectory};
pub use tip::{Tip, find_tip, find_tips};
pub use tip_goal::{NoReach, tip_goal, tip_goals};
