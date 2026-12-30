//! Failures that any device backend can report.

use thiserror::Error;

/// Why a call to a device failed. The text of each variant is shown to the user.
#[derive(Clone, Debug, Error, PartialEq)]
pub enum DeviceError {
    /// No motor has this `MotorId`. Holds the id.
    #[error("no motor has the address {0}")]
    UnknownMotor(String),
    /// A goal for this motor is infinite or not a number. Holds the motor id.
    #[error("the goal for motor {0} is not a finite number")]
    InvalidGoal(String),
    /// No output or input has this id. Holds the id.
    #[error("no output or input has the address {0}")]
    UnknownChannel(String),
    /// A value for this output is infinite or not a number. Holds the output id.
    #[error("the value for output {0} is not a finite number")]
    InvalidValue(String),
    /// The device cannot be reached or did not do what was asked. Holds the reason.
    #[error("the device stopped answering: {0}")]
    Lost(String),
}
