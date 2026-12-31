//! Why a run ended before all contacts were tried, in words for the user.

use device::DeviceError;
use thiserror::Error;

#[derive(Clone, Debug, Error, PartialEq)]
pub enum TouchError {
    #[error("confirm first that the area is clear, and allow a speed, a torque and contacts")]
    NotAllowed,
    #[error("the model has no tip that the motors can lower")]
    NoTip,
    #[error("the model is too uncertain to move near a surface; learn the machine better first")]
    TooUncertain,
    #[error("motor {0} is not in the model or does not report its position")]
    MotorUnknown(String),
    #[error("motor {0} only counts its steps, so it would not notice that it presses on something")]
    OnlyCounts(String),
    #[error("no position above the surface can be reached with the tip as the lowest part")]
    NoPlace,
    #[error("something stopped the machine on its way; motor {0} was held")]
    Bumped(String),
    #[error("another part than the tip touched something")]
    OtherPart,
    #[error("there was no surface where the tip came down {0} times in a row")]
    NoSurface(usize),
    #[error("a motor does not answer: {0}")]
    Motors(String),
}

impl From<DeviceError> for TouchError {
    fn from(error: DeviceError) -> Self {
        Self::Motors(error.to_string())
    }
}
