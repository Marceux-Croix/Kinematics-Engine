//! What a library that runs model files must do, and the choice of that library.
//!
//! There are two. ONNX Runtime is a library that is loaded at start; it is faster. rten is
//! written in Rust and is always built in, so the neural tracker also works without the
//! library. rten took about 1.2 times as long and 0.3 GB more memory
//! (`docs/trials/tracker-comparison.md`).

use crate::ModelError;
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

/// What runs the model files.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Engine<'a> {
    /// ONNX Runtime, with the path of its library.
    OnnxRuntime(&'a Path),
    Rten,
}

impl Engine<'_> {
    /// Loads one copy of a model file.
    pub fn open(self, model: &Path) -> Result<Box<dyn Network>, ModelError> {
        Ok(match self {
            Self::OnnxRuntime(library) => Box::new(crate::onnx_runtime::open(library, model)?),
            Self::Rten => Box::new(crate::rten_network::open(model)?),
        })
    }
}
