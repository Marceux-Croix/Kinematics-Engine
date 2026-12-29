//! What the core may ask and what the safety process answers. One JSON message
//! per line.

use device::{InputInfo, MotorId, MotorInfo, MotorState, OutputInfo, Reading};
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "ask", rename_all = "snake_case")]
pub enum Request {
    /// Shows that the core is alive.
    Alive,
    /// A person confirmed that the area is clear and the power switch in reach.
    AreaIsClear,
    Goal {
        motor: MotorId,
        position: f64,
    },
    /// Asks for lower caps than the hard limits. Higher values have no effect.
    Caps {
        motor: MotorId,
        speed: f64,
        torque: f64,
    },
    /// Sets an output. The value is cut to the safe range.
    Set {
        output: String,
        value: f64,
    },
    Stop,
    /// A person wants to move the arm by hand. Works only from `Ready`.
    Guide,
    /// The person is done. The arm locks until the area is confirmed clear.
    EndGuide,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Mode {
    /// Nobody has confirmed that the area is clear. Nothing moves.
    Locked,
    Ready,
    /// The arm holds itself up with little torque and follows a hand. Requests to
    /// move have no effect.
    Guiding,
    /// The arm holds still until a person confirms again.
    Stopped,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "tell", rename_all = "snake_case")]
pub enum Report {
    /// Sent once at the start.
    Motors { motors: Vec<MotorInfo> },
    /// Sent once at the start, before the motors.
    Channels {
        outputs: Vec<OutputInfo>,
        inputs: Vec<InputInfo>,
    },
    Cycle {
        mode: Mode,
        /// Why the arm stopped, in words for the user.
        reason: Option<String>,
        states: Vec<MotorState>,
        /// What each output is set to now.
        outputs: Vec<(String, f64)>,
        readings: Vec<Reading>,
    },
    /// The motors cannot be used at all.
    Failed { reason: String },
}
