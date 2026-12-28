//! The one set of commands and reports that the window, the command line and
//! other programs share.

mod command;
mod report;

pub use command::{Answer, Command};
pub use report::{ArmState, Hello, Measurable, Preview, Running, ToWindow};
