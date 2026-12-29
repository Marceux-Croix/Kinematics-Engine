//! Follows points with a neural network, LocoTrack, on the processor. The network finds the
//! right place on a machine that has turned far; the picture at full size then makes the
//! place sharp.

mod files;
mod model;
mod quiet_threads;
mod shrink;
mod tracker;

pub use files::TrackerFiles;
pub use model::{Model, ModelError};
pub use tracker::NeuralTracker;
