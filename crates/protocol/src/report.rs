//! What the workbench tells the window and other programs.

use crate::PluginInfo;
use device::{CameraInfo, InputInfo, MotorState, OutputInfo, Reading};
use mechanism::Mechanism;
use safety::messages::Mode;
use sequence::Sequence;
use serde::{Deserialize, Serialize};

/// Sent at the start and each time something in it changes.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Hello {
    pub model: Option<Mechanism>,
    /// Whether the program learned the model by itself.
    pub learned: bool,
    /// Whether the arm exists only in this computer.
    pub simulated: bool,
    pub cameras: Vec<CameraInfo>,
    /// Lengths that the user can measure to give the arm its size.
    pub measurable: Vec<Measurable>,
    pub boxes: Vec<[[f64; 3]; 2]>,
    /// Height below which the arm has never been. Plans stay above it.
    pub floor: Option<f64>,
    pub sequence: Sequence,
    /// Names of the saved sequences.
    pub saved: Vec<String>,
    pub plugins: Vec<PluginInfo>,
    /// The outputs and inputs of the machine besides motors and cameras.
    pub outputs: Vec<OutputInfo>,
    pub inputs: Vec<InputInfo>,
    /// The step that the last check found not possible, with the reason.
    pub problem: Option<(usize, String)>,
}

/// A distance between two joint axes, in the units of the model.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Measurable {
    pub joints: [usize; 2],
    pub distance: f64,
}

/// A planned motion, for the ghost arm.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Preview {
    /// Joint positions, evenly spread over time.
    pub poses: Vec<Vec<f64>>,
    /// How long the ghost takes to show them.
    pub seconds: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ToWindow {
    Hello(Box<Hello>),
    State(Box<ArmState>),
    Preview(Preview),
    Draft(Draft),
    /// The last command was not accepted.
    Refused {
        reason: String,
    },
}

/// What the program understands of the machine while it still learns it, sent each time it
/// changes. It is for the eye only and never the model: nothing is planned or moved with it.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Draft {
    /// `None` ends the display of the draft.
    pub model: Option<Box<Mechanism>>,
}

/// The draft at the present motor positions.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DraftPose {
    /// `None` for a joint that no motor reports.
    pub joints: Vec<Option<f64>>,
    /// For each camera, the draft's links as lines, in fractions of the picture.
    pub skeletons: Vec<Vec<DraftLine>>,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct DraftLine {
    pub ends: [[f64; 2]; 2],
    /// Whether the joint that moves this link is known.
    pub known: bool,
}

/// The part of a planned motion that runs now.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Running {
    /// The present step of the sequence. `None` for a single move.
    pub step: Option<usize>,
    pub paused: bool,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ArmState {
    /// Measured joint positions. `None` for a joint that no motor reports.
    pub joints: Vec<Option<f64>>,
    /// Where each joint was last told to go.
    pub goals: Vec<Option<f64>>,
    /// Place of the tip in the root frame.
    pub tip: Option<[f64; 3]>,
    pub motors: Vec<MotorState>,
    pub mode: Mode,
    /// Share of the learning that is done, while the arm learns.
    pub learning: Option<f64>,
    pub running: Option<Running>,
    /// Whether the arm moves or is about to move because somebody asked.
    pub busy: bool,
    /// Cameras that were bumped. Their pictures no longer fit the model.
    pub bumped: Vec<usize>,
    /// What the user should know, in plain words.
    pub notice: Option<String>,
    /// For each camera, the learned links as lines, in fractions of the picture.
    pub skeletons: Vec<Vec<[[f64; 2]; 2]>>,
    /// The pose of the draft, while there is one.
    pub draft: Option<DraftPose>,
    /// Every tip of the machine. A command names a tip by its place in this list.
    pub tips: Vec<TipMark>,
    /// What each output is set to.
    pub outputs: Vec<OutputValue>,
    pub readings: Vec<Reading>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct OutputValue {
    pub id: String,
    pub value: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TipMark {
    /// In the root frame.
    pub place: [f64; 3],
    /// Where each camera sees it, in fractions of the picture.
    pub seen: Vec<Option<[f64; 2]>>,
}
