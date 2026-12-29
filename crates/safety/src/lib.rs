//! The only code that moves motors and sets outputs. Every other part of the program asks, over
//! the messages in `messages`, and each request is checked against hard limits.

mod client;
mod guard;
mod hand;
mod inputs;
mod limits;
pub mod messages;
mod outputs;

pub use client::GuardedBus;
pub use guard::Guard;
pub use limits::Limits;
