//! Turns what the user asks for (a drag, a held button or a plan) into goals for the joints, one
//! small step per cycle. It talks to no motor: the caller passes the goals to the safety process.
//!
//! A joint is a place where two parts of the machine move against each other. A goal is the
//! position that a joint or motor is told to go to.

mod drag;
mod grip;
mod hold;
mod jog;
mod mover;
mod player;

pub use jog::Jog;
pub use mover::{Blocked, Cycle, Mover, Scene};
pub use player::Progress;
