//! The calls of the WIT interfaces as data. Both ways to run a plugin use them, and
//! the types come from the same WIT file.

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

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    Exporter,
    Explorer,
    Tracker,
    Driver,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "call", rename_all = "snake_case")]
pub enum Call {
    Save {
        model: String,
        settings: Vec<Setting>,
    },
    NextPose {
        poses: Vec<Vec<f64>>,
        reach: f64,
        settings: Vec<Setting>,
    },
    Start {
        first: Picture,
        moving: Vec<Picture>,
        settings: Vec<Setting>,
    },
    Next {
        now: Picture,
    },
    Restart,
    Scan,
    ReadMotor {
        motor: String,
    },
    SetGoal {
        motor: String,
        position: f64,
    },
    SetCaps {
        motor: String,
        speed: f64,
        torque: f64,
    },
    SetTorque {
        motor: String,
        on: bool,
    },
    SetOutput {
        output: String,
        value: f64,
    },
    ReadInput {
        input: String,
    },
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "answer", content = "value", rename_all = "snake_case")]
pub enum Answer {
    Saved(Result<Document, String>),
    Pose(Option<Vec<f64>>),
    Points(Vec<Place>),
    Seen(Vec<Option<Place>>),
    Done,
    Inventory(Inventory),
    Motor(MotorState),
    Input(InputState),
    /// A driver could not do what was asked, and says why.
    Failed(String),
}

impl Call {
    /// Whether an answer is one that this call can have. `points` is the number of
    /// points that the tracker follows.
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

/// A plugin names its file, so the name must not lead anywhere else.
fn is_file_name(name: &str) -> bool {
    let allowed = |c: char| c.is_ascii_alphanumeric() || "._-".contains(c);
    !name.is_empty() && name.len() <= 80 && !name.starts_with('.') && name.chars().all(allowed)
}
