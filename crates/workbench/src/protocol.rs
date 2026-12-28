//! Messages between the workbench and its window.

use device::{CameraInfo, MotorState};
use mechanism::Mechanism;
use safety::messages::Mode;
use serde::{Deserialize, Serialize};

#[derive(Debug, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum FromWindow {
    SetJoint {
        joint: usize,
        position: f64,
    },
    /// A click on a camera picture, as fractions of its width and height.
    Click {
        camera: usize,
        at: [f64; 2],
    },
    Learn,
    Stop,
    /// A person confirmed that the area is clear.
    AreaIsClear,
}

/// Sent at the start and each time the model changes.
#[derive(Clone, Debug, Serialize)]
pub struct Hello {
    pub model: Option<Mechanism>,
    /// Whether the program learned the model by itself.
    pub learned: bool,
    pub cameras: Vec<CameraInfo>,
}

#[derive(Clone, Debug, Serialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ToWindow {
    Hello(Hello),
    State(ArmState),
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ArmState {
    /// Measured joint positions. `None` for a joint that no motor reports.
    pub joints: Vec<Option<f64>>,
    /// Where each joint was last told to go.
    pub goals: Vec<Option<f64>>,
    pub motors: Vec<MotorState>,
    pub mode: Mode,
    /// Share of the learning that is done, while the arm learns.
    pub learning: Option<f64>,
    /// What the user should know, in plain words.
    pub notice: Option<String>,
    /// For each camera, the learned links as lines, in fractions of the picture.
    pub skeletons: Vec<Vec<[[f64; 2]; 2]>>,
}
