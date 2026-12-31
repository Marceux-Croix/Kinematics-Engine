//! What a user or another program can ask for.

use crate::{PluginKind, Relation};
use sequence::{Sequence, TipTarget};
use serde::{Deserialize, Serialize};

/// One request from a user or a program. As JSON it is an object whose `type` field
/// is the name of the variant in snake_case, for example `{"type":"stop"}`.
///
/// Joints are numbered from zero, in the order of the model's joints. A joint
/// position is in radians for a turning joint and in the length units of the model
/// for a sliding one. A tip is the end of a branch of the machine. Places are in the
/// root frame (the fixed coordinate system at the base), in the units of the model.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Command {
    /// A person confirmed that the area is clear.
    AreaIsClear,
    /// Stops every motion and the learning, and puts every output at rest.
    Stop,
    /// Starts to learn the machine and the limits of its joints. Moves motors.
    Learn,
    /// Moves the machine to the pose of the first learning pictures and finds the new
    /// place of each camera that was bumped.
    LookAgain,

    /// Compares the pictures with those of the start position of the learning, for a machine whose
    /// motors only count their steps. When `StartCheck::moves` is set, the machine goes there
    /// first, which moves motors.
    CheckStart,
    /// A person confirms that such a machine stands exactly where its learning began. The program
    /// refuses it when the pictures show something else.
    StandsAtStart {
        /// The command is refused when this is `false`.
        it_stands_there: bool,
    },
    /// Goes back to the start position of the learning, then moves and films what shows
    /// this joint. Moves motors.
    LookAtJoint {
        /// The joint to look at.
        joint: usize,
    },
    /// Touches the table with the tip, gently and several times, and keeps the contacts as a
    /// fact. Moves motors.
    TouchTable {
        /// A person confirmed that only the table is near the machine.
        only_the_table_is_near: bool,
    },
    /// Finds the weight of each part from the load or the power that the motors report. Moves
    /// motors.
    WeighParts {
        /// A person confirmed that the area is clear.
        area_is_clear: bool,
        /// A weight that the person can fasten near the tip when the program asks. It gives
        /// the unit when the motors report load. In grams.
        #[serde(default)]
        known_grams: Option<f64>,
    },
    /// The answer to the question of a weighing: the known weight is on (`true`) or off.
    WeightIsFastened { on: bool },
    /// Adds the measured distance between the axes of two turning joints.
    AddLength {
        /// The two joints.
        joints: [usize; 2],
        /// The distance between their axes, in millimeters.
        millimeters: f64,
        /// The usual error of the ruler, in millimeters. `None` is 1 mm.
        #[serde(default)]
        error: Option<f64>,
    },
    /// Adds how the axes of two joints lie to each other.
    AddRelation {
        /// The two joints.
        joints: [usize; 2],
        /// `parallel`, `right_angle` or `meeting`.
        relation: Relation,
        /// Degrees, or a share of the size for `meeting`. `None` is the usual value.
        #[serde(default)]
        tolerance: Option<f64>,
    },
    /// Records the present motor positions as a touch of a fixed mark.
    AddTouch {
        /// The joint that moves the part with the touching spot.
        joint: usize,
        /// The `id` of the mark. `None` starts a new mark.
        #[serde(default)]
        mark: Option<u32>,
        /// The usual error of a touch, in millimeters, for a new mark. `None` is 1 mm.
        #[serde(default)]
        error: Option<f64>,
    },
    /// Removes one fact, with all its touches.
    RemoveFact {
        /// The `id` in `Hello::helps`.
        id: u32,
    },

    /// Moves one joint to a position, along a planned path.
    SetJoint {
        /// The joint to move.
        joint: usize,
        /// Where it should go.
        position: f64,
    },
    /// A click on a camera picture, as fractions of its width and height.
    Click {
        /// Number of the camera, in the order of `Hello::cameras`.
        camera: usize,
        /// From the left and from the top, each from 0 to 1. The tip moves to the
        /// place under this spot that is as far from the camera as the tip is now.
        at: [f64; 2],
        /// Which tip to move, by its number in the report. `None` is the only tip,
        /// or the one at the end of the longest branch.
        #[serde(default)]
        tip: Option<usize>,
    },
    /// Moves one tip to a place.
    MoveTip {
        /// Where the tip should go.
        place: [f64; 3],
        /// As in `Click`.
        #[serde(default)]
        tip: Option<usize>,
    },
    /// Moves several tips to their places at once.
    MoveTips {
        /// One place for each tip that must move.
        targets: Vec<TipTarget>,
    },
    /// Moves one joint for as long as this is sent again at least every 250 ms.
    JogJoint {
        /// The joint to move.
        joint: usize,
        /// Share of the highest speed, from -1 to 1. The sign gives the direction.
        speed: f64,
    },
    /// Moves a tip in a straight line, also only for as long as this is sent again.
    JogTip {
        /// The direction of the line, in the root frame.
        direction: [f64; 3],
        /// As in `Click`.
        #[serde(default)]
        tip: Option<usize>,
    },
    /// Ends a `JogJoint` or `JogTip` at once and holds the present position.
    EndJog,
    /// Opens or closes the gripper that `SetGripper` named.
    Gripper {
        /// `true` opens it, `false` closes it.
        open: bool,
    },
    /// Sets an output, such as a pump or a heater. The value is cut to its safe
    /// range, and Stop puts the output at rest.
    SetOutput {
        /// The `id` of the output, as `Hello::outputs` lists it.
        output: String,
        /// In the unit of the output.
        value: f64,
    },

    /// Names the joint that opens and closes the gripper.
    SetGripper {
        /// `None` when the machine has no gripper.
        joint: Option<usize>,
        /// Position of that joint when the gripper is open.
        open: f64,
        /// Position of that joint when the gripper is closed.
        closed: f64,
    },
    /// Gives the model its size: the measured distance between the axes of two
    /// neighboring joints.
    SetLength {
        /// The two joints.
        joints: [usize; 2],
        /// The distance between their axes, in millimeters.
        millimeters: f64,
    },
    /// Replaces the boxes that the arm must not touch.
    SetBoxes {
        /// Two opposite corners of each box, in the root frame.
        boxes: Vec<[[f64; 3]; 2]>,
    },

    /// Adds the present position as a step of the sequence.
    AddStep {
        /// Name of the step. `None` gives it a number.
        name: Option<String>,
        /// `true` keeps the places of the tips, `false` the positions of the motors.
        #[serde(default)]
        tip: bool,
    },
    /// Replaces the open sequence.
    SetSequence {
        /// The new sequence.
        sequence: Sequence,
    },
    /// Writes the open sequence to a file that has its name.
    SaveSequence,
    /// Opens a saved sequence in place of the present one.
    OpenSequence {
        /// One of the names in `Hello::saved`.
        name: String,
    },
    /// Plans the sequence and shows it, and moves nothing.
    CheckSequence,
    /// Plans and runs the open sequence. Moves motors.
    RunSequence {
        /// A person has just confirmed that the area is clear. The command is refused
        /// when this is `false`.
        area_is_clear: bool,
    },
    /// Holds a running motion, or lets it go on.
    Pause {
        /// `true` holds it, `false` lets it go on.
        paused: bool,
    },

    /// Lets a person move the arm by hand, and records it.
    Guide,
    /// Ends the hand guiding and adds what was shown as a step.
    EndGuide,
    /// Uses a plugin in place of a built-in part.
    UsePlugin {
        /// The part that the plugin replaces.
        kind: PluginKind,
        /// Name of the plugin. `None` goes back to the built-in part.
        name: Option<String>,
    },
    /// Takes over the version that lies in the plugin's folder now.
    SwapPlugin {
        /// The part whose plugin is loaded again.
        kind: PluginKind,
    },
    /// Sets a control that the plugin declares.
    SetControl {
        /// The part whose plugin has the control.
        kind: PluginKind,
        /// The `name` of the control, as `PluginInfo::controls` lists it.
        control: String,
        /// The new value. A switch is 0 or 1.
        value: f64,
    },
    /// Pulls a joint of a simulated arm as a hand would, during `Guide`. A real arm
    /// refuses it.
    SimulatedHand {
        /// The joint that is pulled.
        joint: usize,
        /// Where it is pulled to. `None` lets go.
        position: Option<f64>,
    },
}

/// Whether a command was accepted. A motion that it starts may still take time.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Answer {
    /// `true` when the command was accepted.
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
            (r#"{"type":"check_start"}"#, Command::CheckStart),
            (
                r#"{"type":"stands_at_start","it_stands_there":true}"#,
                Command::StandsAtStart {
                    it_stands_there: true,
                },
            ),
            (
                r#"{"type":"look_at_joint","joint":1}"#,
                Command::LookAtJoint { joint: 1 },
            ),
            (
                r#"{"type":"weigh_parts","area_is_clear":true,"known_grams":100.0}"#,
                Command::WeighParts {
                    area_is_clear: true,
                    known_grams: Some(100.0),
                },
            ),
            (
                r#"{"type":"weight_is_fastened","on":false}"#,
                Command::WeightIsFastened { on: false },
            ),
            (
                r#"{"type":"touch_table","only_the_table_is_near":true}"#,
                Command::TouchTable {
                    only_the_table_is_near: true,
                },
            ),
            (
                r#"{"type":"add_length","joints":[0,1],"millimeters":120}"#,
                Command::AddLength {
                    joints: [0, 1],
                    millimeters: 120.0,
                    error: None,
                },
            ),
            (
                r#"{"type":"add_relation","joints":[1,2],"relation":"right_angle"}"#,
                Command::AddRelation {
                    joints: [1, 2],
                    relation: Relation::RightAngle,
                    tolerance: None,
                },
            ),
            (
                r#"{"type":"add_touch","joint":2,"mark":1}"#,
                Command::AddTouch {
                    joint: 2,
                    mark: Some(1),
                    error: None,
                },
            ),
            (
                r#"{"type":"remove_fact","id":1}"#,
                Command::RemoveFact { id: 1 },
            ),
        ] {
            assert_eq!(serde_json::from_str::<Command>(text).unwrap(), command);
        }
        assert!(serde_json::from_str::<Command>(r#"{"type":"explode"}"#).is_err());
    }
}
