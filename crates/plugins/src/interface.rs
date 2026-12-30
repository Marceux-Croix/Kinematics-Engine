//! The calls and answers of the plugin interface as data. Both ways to run a plugin use them, and
//! the record types come from the WIT file (`wit/plugin.wit`, which describes the functions of a
//! WebAssembly plugin).
//!
//! For a program plugin each `Call` and `Answer` is one JSON line. Positions of motors are in
//! radians, places in pictures are in pixels from the corner at (0, 0).

use serde::{Deserialize, Serialize};

pub(crate) mod exporter {
    wasmtime::component::bindgen!({
        world: "exporter-plugin",
        path: "wit",
        additional_derives: [serde::Serialize, serde::Deserialize, PartialEq],
    });
}

pub(crate) mod explorer {
    wasmtime::component::bindgen!({
        world: "explorer-plugin",
        path: "wit",
        with: { "kinematics:plugin/types": super::exporter::kinematics::plugin::types },
        additional_derives: [serde::Serialize, serde::Deserialize, PartialEq],
    });
}

pub(crate) mod tracker {
    wasmtime::component::bindgen!({
        world: "tracker-plugin",
        path: "wit",
        with: { "kinematics:plugin/types": super::exporter::kinematics::plugin::types },
        additional_derives: [serde::Serialize, serde::Deserialize, PartialEq],
    });
}

pub(crate) mod driver {
    wasmtime::component::bindgen!({
        world: "driver-plugin",
        path: "wit",
        additional_derives: [serde::Serialize, serde::Deserialize, PartialEq],
    });
}

pub use driver::exports::kinematics::plugin::driver::{
    Input, InputState, Inventory, Motor, MotorState, Output,
};
pub use exporter::exports::kinematics::plugin::exporter::Document;
pub use exporter::kinematics::plugin::types::{Picture, Place, Setting};

/// The version of `wit/plugin.wit` that this program speaks.
pub const API_VERSION: &str = "1";

/// The type of a plugin.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    /// Writes the learned machine to a file.
    Exporter,
    /// Chooses the next pose while the machine learns. A pose is one position for each motor.
    Explorer,
    /// Follows points on the machine from picture to picture.
    Tracker,
    /// Talks to a family of motors, outputs and inputs.
    Driver,
}

/// What the program asks of a plugin. Each plugin type gets only its own calls.
///
/// `Restart` tells a tracker that the machine is back at the pose of the first picture.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "call", rename_all = "snake_case")]
pub enum Call {
    /// Exporter: write this model, a mechanism file in JSON.
    Save {
        model: String,
        settings: Vec<Setting>,
    },
    /// Explorer: choose a pose. `poses` holds the motor positions of each look so far, the start
    /// first. Each motor must stay within `reach` radians of the start.
    NextPose {
        poses: Vec<Vec<f64>>,
        reach: f64,
        settings: Vec<Setting>,
    },
    /// Tracker: pick points in `first`. In `moving` the machine has moved a little.
    Start {
        first: Picture,
        moving: Vec<Picture>,
        settings: Vec<Setting>,
    },
    /// Tracker: find the points in this picture.
    Next {
        now: Picture,
    },
    Restart,
    /// Driver: list all devices.
    Scan,
    /// Driver: read one motor.
    ReadMotor {
        motor: String,
    },
    /// Driver: move a motor toward `position`, in radians.
    SetGoal {
        motor: String,
        position: f64,
    },
    /// Driver: limit speed (radians per second) and torque (fraction of rated torque).
    SetCaps {
        motor: String,
        speed: f64,
        torque: f64,
    },
    /// Driver: turn the torque of a motor on or off.
    SetTorque {
        motor: String,
        on: bool,
    },
    /// Driver: set an output, in its unit.
    SetOutput {
        output: String,
        value: f64,
    },
    /// Driver: read one input.
    ReadInput {
        input: String,
    },
}

/// What a plugin answers.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "answer", content = "value", rename_all = "snake_case")]
pub enum Answer {
    /// To `Save`: the file, or why it cannot be written.
    Saved(Result<Document, String>),
    /// To `NextPose`: motor positions in radians. `None` means that more poses would not help.
    Pose(Option<Vec<f64>>),
    /// To `Start`: the places of the points that are followed.
    Points(Vec<Place>),
    /// To `Next`: one entry for each point, in the same order. `None` means not seen.
    Seen(Vec<Option<Place>>),
    /// To `Restart` and to the driver calls that set something.
    Done,
    /// To `Scan`: the devices.
    Inventory(Inventory),
    /// To `ReadMotor`.
    Motor(MotorState),
    /// To `ReadInput`.
    Input(InputState),
    /// A driver could not do what was asked, and says why.
    Failed(String),
}

impl Call {
    /// Checks that an answer is one that this call can have, with sensible values. `points` is the
    /// number of points that the tracker follows.
    pub(crate) fn accepts(&self, answer: &Answer, points: usize) -> Result<(), String> {
        let finite = |place: &Place| place.x.is_finite() && place.y.is_finite();
        let good = match (self, answer) {
            (Self::Save { .. }, Answer::Saved(Ok(document))) => is_file_name(&document.name),
            (Self::Save { .. }, Answer::Saved(Err(_))) => true,
            (Self::NextPose { .. }, Answer::Pose(None)) => true,
            (Self::NextPose { poses, reach, .. }, Answer::Pose(Some(pose))) => {
                let start = poses.first().map_or(&[][..], Vec::as_slice);
                let near = |(a, b): (&f64, &f64)| (a - b).abs() <= reach + 1e-9;
                pose.len() == start.len() && pose.iter().zip(start).all(near)
            }
            (Self::Start { .. }, Answer::Points(places)) => places.iter().all(finite),
            (Self::Next { .. }, Answer::Seen(places)) => {
                places.len() == points && places.iter().flatten().all(finite)
            }
            (Self::Restart, Answer::Done) => true,
            (Self::Scan, Answer::Inventory(_)) => true,
            (Self::ReadMotor { .. }, Answer::Motor(_) | Answer::Failed(_)) => true,
            (Self::ReadInput { .. }, Answer::Input(_) | Answer::Failed(_)) => true,
            (
                Self::SetGoal { .. }
                | Self::SetCaps { .. }
                | Self::SetTorque { .. }
                | Self::SetOutput { .. },
                Answer::Done | Answer::Failed(_),
            ) => true,
            _ => false,
        };
        good.then_some(())
            .ok_or_else(|| "it gave an answer that makes no sense".into())
    }
}

/// Whether an exporter may use this file name: up to 80 ASCII letters, numbers, `.`, `_` and `-`,
/// not starting with a dot. So it cannot point into another folder.
fn is_file_name(name: &str) -> bool {
    let allowed = |c: char| c.is_ascii_alphanumeric() || "._-".contains(c);
    !name.is_empty() && name.len() <= 80 && !name.starts_with('.') && name.chars().all(allowed)
}
