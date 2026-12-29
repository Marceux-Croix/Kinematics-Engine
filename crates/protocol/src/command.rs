//! What a user or another program can ask for.

use crate::PluginKind;
use sequence::{Sequence, TipTarget};
use serde::{Deserialize, Serialize};

/// Joints are numbered from zero. Places are in the root frame, in the units of the
/// model.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Command {
    /// A person confirmed that the area is clear.
    AreaIsClear,
    Stop,
    Learn,
    /// Finds the place of a camera that was bumped.
    LookAgain,

    SetJoint {
        joint: usize,
        position: f64,
    },
    /// A click on a camera picture, as fractions of its width and height.
    Click {
        camera: usize,
        at: [f64; 2],
        /// Which tip to move, by its number in the report. `None` is the only tip,
        /// or the one at the end of the longest branch.
        #[serde(default)]
        tip: Option<usize>,
    },
    MoveTip {
        place: [f64; 3],
        #[serde(default)]
        tip: Option<usize>,
    },
    /// Moves several tips to their places at once.
    MoveTips {
        targets: Vec<TipTarget>,
    },
    /// Moves while it is sent again at least every 250 ms.
    JogJoint {
        joint: usize,
        /// From -1 to 1.
        speed: f64,
    },
    /// Moves the tip in a straight line, also only while it is sent again.
    JogTip {
        direction: [f64; 3],
        #[serde(default)]
        tip: Option<usize>,
    },
    EndJog,
    Gripper {
        open: bool,
    },
    /// Sets an output, such as a pump or a heater. The value is cut to its safe
    /// range, and Stop puts the output at rest.
    SetOutput {
        output: String,
        value: f64,
    },

    /// Names the joint that opens the gripper. `None` when the arm has none.
    SetGripper {
        joint: Option<usize>,
        open: f64,
        closed: f64,
    },
    /// The distance between the axes of two neighboring joints.
    SetLength {
        joints: [usize; 2],
        millimeters: f64,
    },
    /// Boxes that the arm must not touch: two opposite corners each.
    SetBoxes {
        boxes: Vec<[[f64; 3]; 2]>,
    },

    /// Adds the present position as a step, as a pose or as a place of the tip.
    AddStep {
        name: Option<String>,
        #[serde(default)]
        tip: bool,
    },
    SetSequence {
        sequence: Sequence,
    },
    SaveSequence,
    OpenSequence {
        name: String,
    },
    /// Plans the sequence and shows it, and moves nothing.
    CheckSequence,
    RunSequence {
        /// A person has just confirmed that the area is clear.
        area_is_clear: bool,
    },
    Pause {
        paused: bool,
    },

    /// Lets a person move the arm by hand, and records it.
    Guide,
    /// Ends the hand guiding and adds what was shown as a step.
    EndGuide,
    /// Uses a plugin in place of a built-in part. `None` goes back to the built-in
    /// part.
    UsePlugin {
        kind: PluginKind,
        name: Option<String>,
    },
    /// Takes over the version that lies in the plugin's folder now.
    SwapPlugin {
        kind: PluginKind,
    },
    /// Sets a control that the plugin declares.
    SetControl {
        kind: PluginKind,
        control: String,
        value: f64,
    },
    /// Pulls a joint of a simulated arm as a hand would. A real arm has no use for
    /// it.
    SimulatedHand {
        joint: usize,
        position: Option<f64>,
    },
}

/// Whether a command was accepted. A motion that it starts may still take time.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Answer {
    pub ok: bool,
    /// Why not, in words for the user.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
}

impl From<Result<(), String>> for Answer {
    fn from(result: Result<(), String>) -> Self {
        Self {
            ok: result.is_ok(),
            reason: result.err(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn commands_have_the_names_that_other_programs_use() {
        for (text, command) in [
            (r#"{"type":"stop"}"#, Command::Stop),
            (
                r#"{"type":"set_joint","joint":2,"position":0.5}"#,
                Command::SetJoint {
                    joint: 2,
                    position: 0.5,
                },
            ),
            (
                r#"{"type":"set_output","output":"heater","value":0.5}"#,
                Command::SetOutput {
                    output: "heater".into(),
                    value: 0.5,
                },
            ),
            (
                r#"{"type":"move_tip","place":[1,2,3]}"#,
                Command::MoveTip {
                    place: [1.0, 2.0, 3.0],
                    tip: None,
                },
            ),
            (
                r#"{"type":"add_step","name":null}"#,
                Command::AddStep {
                    name: None,
                    tip: false,
                },
            ),
        ] {
            assert_eq!(serde_json::from_str::<Command>(text).unwrap(), command);
        }
        assert!(serde_json::from_str::<Command>(r#"{"type":"explode"}"#).is_err());
    }
}
