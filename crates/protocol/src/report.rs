//! What the workbench tells the window and other programs.

use crate::{Helps, PluginInfo, Weighing};
use device::{CameraInfo, InputInfo, MotorState, OutputInfo, Reading};
use mechanism::Mechanism;
use safety::messages::Mode;
use sequence::Sequence;
use serde::{Deserialize, Serialize};

/// Sent at the start and each time something in it changes.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Hello {
    /// The model of the machine: its links, joints and cameras. `None` before it is
    /// learned.
    pub model: Option<Mechanism>,
    /// Whether the program learned the model by itself.
    pub learned: bool,
    /// Whether the arm exists only in this computer.
    pub simulated: bool,
    /// Name and picture size of each camera. A camera's number is its place in this list.
    pub cameras: Vec<CameraInfo>,
    /// Lengths that the user can measure to give the arm its size.
    pub measurable: Vec<Measurable>,
    /// Boxes that the arm must not touch: two opposite corners each, in the root frame.
    pub boxes: Vec<[[f64; 3]; 2]>,
    /// Height below which the arm has never been. Plans stay above it.
    pub floor: Option<f64>,
    /// The open sequence.
    pub sequence: Sequence,
    /// Names of the saved sequences.
    pub saved: Vec<String>,
    /// The plugins in the plugins folder.
    pub plugins: Vec<PluginInfo>,
    /// The outputs and inputs of the machine besides motors and cameras.
    pub outputs: Vec<OutputInfo>,
    /// The sensors of the machine besides cameras.
    pub inputs: Vec<InputInfo>,
    /// The step that the last check found not possible, with the reason.
    pub problem: Option<(usize, String)>,
    /// The optional helps for a joint that stays unknown.
    #[serde(default)]
    pub helps: Helps,
    /// The weights of the parts. `None` before a weighing, and after the model or its size
    /// changed.
    #[serde(default)]
    pub weighing: Option<Weighing>,
}

/// A distance between two joint axes, in the units of the model.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Measurable {
    /// The two joints, numbered from zero.
    pub joints: [usize; 2],
    /// The present distance between their axes.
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

/// One message from the workbench to the window. In JSON the field `type` names
/// the variant, and the fields of its content lie beside it.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ToWindow {
    /// What changes seldom: the model, the sequence, the plugins.
    Hello(Box<Hello>),
    /// What the machine does now. Sent in every cycle of the control loop.
    State(Box<ArmState>),
    /// A newly planned motion for the ghost arm. An empty one removes the ghost.
    Preview(Preview),
    /// The unfinished model during learning.
    Draft(Draft),
    /// The last command was not accepted.
    Refused {
        /// Why not, in words for the user.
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

/// One link of the draft as it appears in a camera picture.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct DraftLine {
    /// The two ends, each from the left and from the top, as fractions of the picture.
    pub ends: [[f64; 2]; 2],
    /// Whether the joint that moves this link is known.
    pub known: bool,
}

/// The part of a planned motion that runs now.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Running {
    /// The present step of the sequence. `None` for a single move.
    pub step: Option<usize>,
    /// Whether the motion is held.
    pub paused: bool,
}

/// A job that moves the machine on its own. In JSON the field `kind` names the variant.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Job {
    Learning,
    /// The way back to the start position, then the second look at this joint.
    LookAtJoint {
        joint: usize,
    },
    TouchTable,
    /// The motors hold, lift and lower to find the weight of each part.
    WeighParts {
        /// The joint that is measured now.
        joint: Option<usize>,
        /// The program waits for a person: `true` to put the known weight on, `false` to
        /// take it off. The answer is the command `weight_is_fastened`.
        ask: Option<bool>,
    },
}

/// What the machine does at this moment.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ArmState {
    /// Measured joint positions. `None` for a joint that no motor reports.
    pub joints: Vec<Option<f64>>,
    /// Where each joint was last told to go.
    pub goals: Vec<Option<f64>>,
    /// Place of the tip in the root frame.
    pub tip: Option<[f64; 3]>,
    /// The last reading of each motor.
    pub motors: Vec<MotorState>,
    /// The mode of the safety process: locked, ready, guiding or stopped.
    pub mode: Mode,
    /// The job that runs, if any.
    pub job: Option<Job>,
    /// Share of the job that is done, while it moves the machine to learn: learning, a second
    /// look or the touches of the table.
    pub learning: Option<f64>,
    /// The planned motion that runs, if any.
    pub running: Option<Running>,
    /// Whether the arm moves or is about to move because somebody asked.
    pub busy: bool,
    /// Cameras that were bumped. Their pictures no longer fit the model.
    pub bumped: Vec<usize>,
    /// What the user should know, in plain words.
    pub notice: Option<String>,
    /// Why the machine cannot be driven until its start position is checked. Absent when the
    /// positions of all motors are sure.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start_check: Option<StartCheck>,
    /// For each camera, the learned links as lines, in fractions of the picture.
    pub skeletons: Vec<Vec<[[f64; 2]; 2]>>,
    /// The pose of the draft, while there is one.
    pub draft: Option<DraftPose>,
    /// Every tip of the machine. A command names a tip by its place in this list.
    pub tips: Vec<TipMark>,
    /// What each output is set to.
    pub outputs: Vec<OutputValue>,
    /// The last value of each input. An input that gave no reading is left out.
    pub readings: Vec<Reading>,
}

/// The positions of motors that only count their steps are not sure, for example after a new start
/// with a saved model. The machine is not driven until they are.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct StartCheck {
    /// The reason and what helps, in words for the user.
    pub why: String,
    /// Whether the command `check_start` can help. Otherwise only a person can confirm the start
    /// position, or the machine learns again.
    pub can_look: bool,
    /// Whether `check_start` moves the machine to its start position first.
    pub moves: bool,
    /// Whether the program looks at the pictures now.
    pub looks: bool,
}

/// The present setting of one output.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct OutputValue {
    /// The `id` of the output, as in `Hello::outputs`.
    pub id: String,
    /// In the unit of the output.
    pub value: f64,
}

/// Where one tip (end of a branch of the machine) is.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TipMark {
    /// In the root frame.
    pub place: [f64; 3],
    /// Where each camera sees it, in fractions of the picture.
    pub seen: Vec<Option<[f64; 2]>>,
}
