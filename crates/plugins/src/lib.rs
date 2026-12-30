//! Runs plugins (add-ons that extend the program). A plugin gets data and gives an answer, and when
//! it fails the program goes on. Only a driver (a plugin that talks to devices) reaches devices,
//! and only the safety process calls one.
//!
//! The interface is version 1 and stable, see `docs/PLUGINS.md`.

mod adapters;
mod driver;
mod driver_serve;
mod interface;
mod lines;
mod manifest;
mod process;
mod replay;
mod runner;
mod serve;
mod shelf;
mod slot;
mod wasm;

pub use adapters::{PluginExplorer, PluginTracker, SharedSlot, save_with, share};
pub use driver::DriverBus;
pub use driver_serve::serve_driver;
pub use interface::{
    API_VERSION, Answer, Call, Document, Input, InputState, Inventory, Kind, Motor, MotorState,
    Output, Picture, Place, Setting,
};
pub use manifest::{Control, Manifest, ManifestError, Permission, Run};
pub use replay::{Replayed, replay, sample};
pub use runner::Fault;
pub use serve::serve;
pub use shelf::{Listed, Shelf};
pub use slot::{Slot, SwapError};
