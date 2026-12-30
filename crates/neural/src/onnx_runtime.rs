//! Runs a model file with ONNX Runtime, a library that is loaded at start.

use crate::{
    ModelError,
    engine::{Array, Input, Network},
};
use ort::{
    environment::Environment,
    ep::CPU,
    session::{Session, SessionInputValue},
    value::TensorRef,
};
use std::{borrow::Cow, path::Path, sync::Mutex};

/// Loads the runtime library, if that was not done before, and one model file.
pub(crate) fn open(library: &Path, model: &Path) -> Result<Session, ModelError> {
    let runtime = runtime(library)?;
    // One thread for each run: the copies run side by side, see `pool`. The arena is off
    // because it keeps the most that each copy ever needed: with it on, the peak of a
    // learning run was 8.8 GB, with it off 6.3 GB. It does not change the numbers.
    let mut builder = Session::builder(&runtime)?
        .with_intra_threads(1)
        .map_err(ort::Error::from)?
        .with_execution_providers([CPU::default().with_arena_allocator(false).build()])
        .map_err(ort::Error::from)?;
    Ok(builder.commit_from_file(model)?)
}

impl Network for Session {
    fn run(&mut self, inputs: &[Input], outputs: &[&str]) -> Result<Vec<Array>, ModelError> {
        let names: Vec<String> = if outputs.is_empty() {
            self.outputs().iter().map(|o| o.name().into()).collect()
        } else {
            outputs.iter().map(|&name| name.into()).collect()
        };
        let mut lent: Vec<(Cow<str>, SessionInputValue)> = vec![];
        for input in inputs {
            let shape: Vec<i64> = input.shape.iter().map(|&size| size as i64).collect();
            let tensor = TensorRef::from_array_view((shape, input.values))?;
            lent.push((input.name.into(), tensor.into()));
        }
        let results = Session::run(self, lent)?;
        let read = |name: String| -> Result<Array, ModelError> {
            let (shape, values) = results[name.as_str()].try_extract_tensor::<f32>()?;
            Ok(Array {
                shape: shape.iter().map(|&size| size as usize).collect(),
                values: values.to_vec(),
                name,
            })
        };
        names.into_iter().map(read).collect()
    }
}

/// The library allows one environment in a program, so all models share it.
fn runtime(library: &Path) -> Result<Environment, ModelError> {
    static SHARED: Mutex<Option<Environment>> = Mutex::new(None);
    let mut shared = SHARED.lock().expect("no panic while locked");
    if let Some(environment) = &*shared {
        return Ok(environment.clone());
    }
    let made = ort::init_from(library)
        .map_err(|error| ModelError::Library(error.to_string()))?
        .with_telemetry(false)
        .build()?;
    Ok(shared.insert(made).clone())
}
