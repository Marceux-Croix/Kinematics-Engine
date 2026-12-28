//! Messages between the workbench and its window.

use device::{CameraInfo, MotorInfo, MotorState};
use mechanism::Mechanism;
use serde::{Deserialize, Serialize};

#[derive(Debug, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum FromWindow {
    SetJoint { joint: usize, position: f64 },
    Stop,
    Resume,
}

#[derive(Clone, Debug, Serialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ToWindow {
    Hello {
        model: Option<Mechanism>,
        motors: Vec<MotorInfo>,
        cameras: Vec<CameraInfo>,
    },
    State(ArmState),
}

#[derive(Clone, Debug, Default, PartialEq, Serialize)]
pub struct ArmState {
    /// Measured joint positions. `None` for a joint that no motor reports.
    pub joints: Vec<Option<f64>>,
    /// Where each joint was last told to go.
    pub goals: Vec<Option<f64>>,
    pub motors: Vec<MotorState>,
    pub stopped: bool,
    /// What went wrong, in words for the user.
    pub fault: Option<String>,
}
