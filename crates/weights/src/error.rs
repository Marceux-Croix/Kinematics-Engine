//! Why the weight cannot be measured.

use device::DeviceError;
use mechanism::GraphError;
use thiserror::Error;

#[derive(Debug, Error)]
pub enum Error {
    #[error("the motors report neither load nor electrical power, so no weight can be measured")]
    NothingReported,
    #[error("there are no readings")]
    NoSamples,
    #[error("closed loops of parts are not supported yet")]
    Loops,
    #[error("a reading names a motor or a part that the model does not have")]
    Mismatch,
    #[error("motor {0} gave no {1}")]
    Missing(String, &'static str),
    #[error("motor {0} did not arrive")]
    Stalled(String),
    #[error(transparent)]
    Device(#[from] DeviceError),
    #[error(transparent)]
    Model(#[from] GraphError),
}
