//! Failures that any device backend can report.

use thiserror::Error;

#[derive(Clone, Debug, Error, PartialEq)]
pub enum DeviceError {
    #[error("no motor has the address {0}")]
    UnknownMotor(String),
    #[error("the goal for motor {0} is not a finite number")]
    InvalidGoal(String),
    #[error("the device stopped answering: {0}")]
    Lost(String),
}
