//! The append-only record of a session: every picture, command, motor reading and
//! result, with its time. A recorded session can be read back without hardware.

mod entry;
mod reader;
mod writer;

pub use entry::{Entry, Event, LogError};
pub use reader::SessionReader;
pub use writer::SessionWriter;
