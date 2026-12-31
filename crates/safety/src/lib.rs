//! The only code that moves motors and sets outputs. Every other part of the program asks, over the
//! messages in `messages`, and each request is checked against hard limits.
//!
//! `Guard` holds the rules and runs in the safety process (`main.rs`). `GuardedBus` is the side of
//! the main program (the core): it starts that process and offers the `device` traits on top of the
//! messages.

mod client;
mod counts;
mod guard;
mod hand;
mod inputs;
mod limits;
pub mod messages;
mod outputs;
mod pace;
mod stall;

pub use client::GuardedBus;
pub use guard::Guard;
pub use limits::Limits;
