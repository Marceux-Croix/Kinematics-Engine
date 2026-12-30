//! Follows points with a neural network, LocoTrack, on the processor. The network finds the
//! right place on a machine that has turned far; the picture at full size then makes the
//! place sharp.

#[cfg(all(test, feature = "rten"))]
mod agreement_tests;
mod engine;
mod files;
mod memory;
mod model;
mod onnx_runtime;
mod pool;
#[cfg(feature = "rten")]
mod rten_network;
mod shrink;
mod tracker;

pub use files::TrackerFiles;
pub use model::{Model, ModelError};
pub use tracker::NeuralTracker;
