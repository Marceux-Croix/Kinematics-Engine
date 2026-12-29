//! Failures that any device backend can report.

use thiserror::Error;

#[derive(Clone, Debug, Error, PartialEq)]
pub enum DeviceError {
    #[error("no motor has the address {0}")]
    UnknownMotor(String),
    #[error("the goal for motor {0} is not a finite number")]
    InvalidGoal(String),
    #[error("no output or input has the address {0}")]
    UnknownChannel(String),
    #[error("the value for output {0} is not a finite number")]
    InvalidValue(String),
    #[error("the device stopped answering: {0}")]
    Lost(String),
}
