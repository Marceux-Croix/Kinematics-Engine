//! What a library that runs model files must do, and the choice of that library.
//!
//! There are two. ONNX Runtime is the usual one. rten, built with the feature `rten`, is
//! written in Rust: on Windows the program then needs no library from Microsoft. rten took
//! about 1.2 times as long and 0.3 GB more memory (`docs/trials/tracker-comparison.md`), so
//! it is not the usual one.

use crate::{ModelError, TrackerFiles};
use std::path::Path;

/// One named array of numbers that goes into a model file or comes out of it.
#[derive(Clone)]
pub(crate) struct Array {
    pub name: String,
    pub shape: Vec<usize>,
    pub values: Vec<f32>,
}

/// An array that is lent to a model file for one run.
pub(crate) struct Input<'a> {
    pub name: &'a str,
    pub shape: &'a [usize],
    pub values: &'a [f32],
}

/// One loaded copy of a model file. It runs on one processor.
pub(crate) trait Network: Send {
    /// Runs the file and gives the outputs with these names, in this order. No names means
    /// all outputs, in the order of the file.
    fn run(&mut self, inputs: &[Input], outputs: &[&str]) -> Result<Vec<Array>, ModelError>;
}

/// The library that runs the model files.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Engine {
    OnnxRuntime,
    #[cfg(feature = "rten")]
    Rten,
}

impl Engine {
    /// The one that this build uses.
    #[cfg(not(feature = "rten"))]
    pub const CHOSEN: Self = Self::OnnxRuntime;
    #[cfg(feature = "rten")]
    pub const CHOSEN: Self = Self::Rten;

    /// Whether it needs the runtime library file next to the model files.
    pub fn needs_library(self) -> bool {
        self == Self::OnnxRuntime
    }

    /// Loads one copy of a model file.
    pub fn open(self, files: &TrackerFiles, model: &Path) -> Result<Box<dyn Network>, ModelError> {
        Ok(match self {
            Self::OnnxRuntime => Box::new(crate::onnx_runtime::open(&files.library, model)?),
            #[cfg(feature = "rten")]
            Self::Rten => Box::new(crate::rten_network::open(model)?),
        })
    }
}
