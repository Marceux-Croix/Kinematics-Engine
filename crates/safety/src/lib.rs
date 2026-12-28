//! The only code that moves motors. Every other part of the program asks, over
//! the messages in `messages`, and each request is checked against hard limits.

mod client;
mod guard;
mod hand;
mod limits;
pub mod messages;

pub use client::GuardedBus;
pub use guard::Guard;
pub use limits::Limits;
