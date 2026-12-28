//! Runs plugins. A plugin gets data and gives an answer; it can reach neither the
//! motors nor the rest of the program, and when it fails the program goes on.

mod adapters;
mod interface;
mod manifest;
mod process;
mod replay;
mod runner;
mod shelf;
mod slot;
mod wasm;

pub use adapters::{PluginExplorer, PluginTracker, SharedSlot, save_with, share};
pub use interface::{Answer, Call, Document, Kind, Picture, Place, Setting};
pub use manifest::{Control, Manifest, ManifestError, Permission, Run};
pub use replay::{Replayed, replay, sample};
pub use runner::Fault;
pub use shelf::{Listed, Shelf};
pub use slot::{Slot, SwapError};
