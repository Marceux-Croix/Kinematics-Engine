//! The append-only record of a session, with the time of each entry: motor goals and readings,
//! stops, results such as learned models, and pictures when asked. A recorded session can be read
//! back without hardware.
//!
//! A session is a folder with `entries.jsonl` (one JSON entry per line) and `pictures.rgb` (the
//! pixels of all pictures).

mod entry;
mod reader;
mod writer;

pub use entry::{Entry, Event, LogError};
pub use reader::SessionReader;
pub use writer::SessionWriter;
