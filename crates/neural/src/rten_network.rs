//! Runs a model file with rten, an inference engine written in Rust.

use crate::{
    ModelError,
    engine::{Array, Input, Network},
};
use rten::{Model, NodeId, RunOptions, ThreadPool, ValueOrView};
use rten_tensor::{Tensor, TensorView, prelude::*};
use std::{path::Path, sync::Arc};

/// A loaded model file and the one thread that runs it.
pub(crate) struct RtenNetwork {
    model: Model,
    /// Without an own pool, all copies share the pool of the library, and with one thread
    /// there they would wait for each other.
    pool: Arc<ThreadPool>,
}

/// Loads one model file.
pub(crate) fn open(path: &Path) -> Result<RtenNetwork, ModelError> {
    let model = Model::load_file(path).map_err(failed)?;
    let pool = Arc::new(ThreadPool::with_num_threads(1));
    // The work runs on the thread of the pool, so that thread must step back itself.
    pool.run(vision::step_back);
    Ok(RtenNetwork { model, pool })
}

fn failed(error: impl std::fmt::Display) -> ModelError {
    ModelError::BuiltIn(error.to_string())
}

impl Network for RtenNetwork {
    fn run(&mut self, inputs: &[Input], outputs: &[&str]) -> Result<Vec<Array>, ModelError> {
        let node = |name: &str| self.model.node_id(name).map_err(failed);
        let lent = inputs.iter().map(|input| {
            let view = TensorView::from_data(input.shape, input.values);
            Ok((node(input.name)?, ValueOrView::from(view)))
        });
        let lent: Vec<_> = lent.collect::<Result<_, ModelError>>()?;
        let wanted: Vec<NodeId> = if outputs.is_empty() {
            self.model.output_ids().to_vec()
        } else {
            let ids = outputs.iter().map(|name| node(name));
            ids.collect::<Result<_, _>>()?
        };
        let options = RunOptions::default().with_thread_pool(Some(self.pool.clone()));
        let results = self
            .model
            .run(lent, &wanted, Some(options))
            .map_err(failed)?;
        let read = |(value, id): (rten::Value, &NodeId)| -> Result<Array, ModelError> {
            let info = self.model.node_info(*id);
            let name = info.as_ref().and_then(|info| info.name());
            let name = name.ok_or_else(|| failed("an output has no name"))?.into();
            let tensor: Tensor<f32> = value
                .into_tensor()
                .ok_or_else(|| failed("an output is not a list of numbers"))?;
            Ok(Array {
                name,
                shape: tensor.shape().to_vec(),
                values: tensor.to_vec(),
            })
        };
        results.into_iter().zip(&wanted).map(read).collect()
    }
}
