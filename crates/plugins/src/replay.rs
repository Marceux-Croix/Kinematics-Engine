//! Runs a recorded session through a plugin again, to try the plugin without an arm.

use crate::{
    interface::{Call, Kind, Picture, Setting},
    runner::Fault,
    slot::Slot,
};
use serde::Deserialize;
use session_log::{Event, LogError, SessionReader};
use vision::average;

/// The module names under which the workbench records learned models.
const MODELS: [&str; 2] = ["estimator", "limits"];
/// The module name under which the workbench records the looks of a learning run.
const LOOKS: &str = "watched";

/// The part of a recorded learning run that an explorer needs: the motor positions of each look.
#[derive(Deserialize)]
struct Looks {
    motors: Vec<Vec<f64>>,
}

/// The result of a replay.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Replayed {
    /// Number of calls that the plugin answered.
    pub calls: usize,
}

/// Builds the calls for a plugin of this kind from a recorded session. Empty when the session holds
/// nothing for it, as for a driver.
pub fn sample(
    session: &SessionReader,
    kind: Kind,
    settings: &[Setting],
) -> Result<Vec<Call>, LogError> {
    let settings = || settings.to_vec();
    let mut calls = vec![];
    let mut started = vec![];
    for entry in session.entries() {
        match (&entry.event, kind) {
            (Event::Result { module, value }, Kind::Exporter)
                if MODELS.contains(&module.as_str()) =>
            {
                calls.push(Call::Save {
                    model: value.to_string(),
                    settings: settings(),
                });
            }
            (Event::Result { module, value }, Kind::Explorer) if module == LOOKS => {
                let looks = Looks::deserialize(value).ok();
                let motors = looks.map(|looks| looks.motors).unwrap_or_default();
                const EVERY: usize = 10;
                for count in (1..=motors.len()).step_by(EVERY) {
                    calls.push(Call::NextPose {
                        poses: motors[..count].to_vec(),
                        reach: 0.45,
                        settings: settings(),
                    });
                }
            }
            (Event::Picture { camera: 0, .. }, Kind::Tracker) => {
                let picture = Picture::from(&average(&[session.picture(entry)?]));
                if calls.is_empty() && started.is_empty() {
                    started.push(picture);
                } else if let Some(first) = started.pop() {
                    calls.push(Call::Start {
                        first,
                        moving: vec![picture],
                        settings: settings(),
                    });
                } else {
                    calls.push(Call::Next { now: picture });
                }
            }
            _ => {}
        }
    }
    Ok(calls)
}

/// Sends the whole session through the plugin in `slot`. The first bad answer ends it.
pub fn replay(session: &SessionReader, slot: &mut Slot) -> Result<Replayed, ReplayError> {
    let calls = sample(session, slot.manifest().kind, slot.settings())?;
    for (index, call) in calls.iter().enumerate() {
        slot.call(call)
            .map_err(|fault| ReplayError::Plugin(index + 1, fault))?;
    }
    Ok(Replayed { calls: calls.len() })
}

/// Why a replay ended early.
#[derive(Debug, thiserror::Error)]
pub enum ReplayError {
    /// The session cannot be read.
    #[error(transparent)]
    Session(#[from] LogError),
    /// The plugin failed at this call, counted from 1.
    #[error("at call {0}, {1}")]
    Plugin(usize, Fault),
}
