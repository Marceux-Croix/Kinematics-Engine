//! The messages between the core (the main program) and the safety process: what it may ask and
//! what is answered. One JSON message per line.

use device::{InputInfo, MotorId, MotorInfo, MotorState, OutputInfo, Reading};
use serde::{Deserialize, Serialize};

/// What the core asks of the safety process.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "ask", rename_all = "snake_case")]
pub enum Request {
    /// Shows that the core still runs. See `Limits::silence`.
    Alive,
    /// A person confirmed that the area is clear and the power switch in reach.
    AreaIsClear,
    /// Moves a motor toward `position`, in radians. Cut to the limits, and ignored unless the mode
    /// is `Ready`.
    Goal {
        motor: MotorId,
        position: f64,
    },
    /// Sets the speed cap (radians per second) and torque cap (fraction of rated torque) of a
    /// motor. Values above the hard limits are cut to them.
    Caps {
        motor: MotorId,
        speed: f64,
        torque: f64,
    },
    /// Sets an output, in its unit. The value is cut to the safe range, and ignored unless the mode
    /// is `Ready`.
    Set {
        output: String,
        value: f64,
    },
    Stop,
    /// A person wants to move the arm by hand. Works only from `Ready`, with the arm at rest.
    Guide,
    /// The person is done. The arm locks until the area is confirmed clear.
    EndGuide,
}

/// What the safety process allows now.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Mode {
    /// Nobody has confirmed that the area is clear. Nothing moves.
    Locked,
    /// Goals and outputs are accepted.
    Ready,
    /// The arm holds itself up with little torque and follows a hand. Requests to move have no
    /// effect.
    Guiding,
    /// The arm holds still until a person confirms again.
    Stopped,
}

/// What the safety process tells the core.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "tell", rename_all = "snake_case")]
pub enum Report {
    /// The facts of every motor. Sent once at the start.
    Motors { motors: Vec<MotorInfo> },
    /// The facts of the other outputs and inputs. Sent once at the start, before the motors.
    Channels {
        outputs: Vec<OutputInfo>,
        inputs: Vec<InputInfo>,
    },
    /// The state after one control cycle, about every 20 ms.
    Cycle {
        mode: Mode,
        /// Why the arm stopped, in words for the user.
        reason: Option<String>,
        /// The readings of the motors.
        states: Vec<MotorState>,
        /// What each output is set to now, as (id, value).
        outputs: Vec<(String, f64)>,
        /// The newest reading of each input.
        readings: Vec<Reading>,
    },
    /// The devices cannot be used at all.
    Failed { reason: String },
}
