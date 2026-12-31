//! Simulated devices that speak the protocols byte by byte, and lines to reach them.
//!
//! `SimLink` is a line with a clock of its own, on which bytes take the time that they take at the
//! real line speed. `Terminal` puts the same device behind a pseudo-terminal, which looks like a
//! serial port to the program. No simulated device opens a port of the computer.

mod dynamixel_bank;
mod feetech_bank;
mod grbl_board;
mod shaft;
mod sim_link;
mod stepper_bank;
#[cfg(unix)]
mod terminal;

pub use dynamixel_bank::DynamixelBank;
pub use feetech_bank::FeetechBank;
pub use grbl_board::GrblBoard;
pub use shaft::Shaft;
pub use sim_link::{SimLink, Trouble};
pub use stepper_bank::StepperBank;
#[cfg(unix)]
pub use terminal::Terminal;

use crate::{StepsPerTurn, chain::Chain};
use std::time::Duration;

/// A simulated device on a line. It may be several motors.
pub trait Device: Send {
    /// Takes the bytes that the program sent at this line speed. Returns the answers.
    fn take(&mut self, bytes: &[u8], baud: u32) -> Vec<u8>;

    /// Lets time pass.
    fn step(&mut self, time: Duration);

    /// The motors, for a look at the truth.
    fn shafts(&mut self) -> Vec<&mut Shaft>;

    /// How often permanent memory was written. It must stay 0.
    fn permanent_writes(&self) -> usize;
}

/// Looks for motors on a simulated line, as `identify` does. The steppers of `GrblBoard` have 3200
/// steps for each turn.
pub fn search(line: &SimLink) -> Result<Option<Chain>, String> {
    let steps = StepsPerTurn::new(3200).ok();
    crate::identify(Box::new(line.clone()), steps)
}
