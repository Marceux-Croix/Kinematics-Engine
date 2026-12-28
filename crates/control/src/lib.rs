//! Turns what the user asks for into joint goals, one small step per cycle. It
//! talks to no motor: the caller passes the goals to the safety process.

mod grip;
mod hold;
mod jog;
mod mover;
mod player;

pub use jog::Jog;
pub use mover::{Blocked, Cycle, Mover, Scene};
pub use player::Progress;
