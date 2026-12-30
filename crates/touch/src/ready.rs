//! Whether a model is good enough to move near a surface. Nothing moves here, so a caller can
//! ask before it offers a run.

use crate::{
    TouchError,
    far_end::far_end,
    uncertainty::{size, tip_uncertainty},
};
use mechanism::{LinkId, Mechanism};
use motion::Tip;

/// The clearance of free moves: this many times the usual error of the tip, and at least this share
/// of the size of the machine.
const SURE: f64 = 2.0;
const LEAST: f64 = 0.02;
/// With a clearance above this share of the size, the machine must be learned better first.
const MOST: f64 = 0.1;

/// What a run needs to know of the model before it plans.
pub(crate) struct Ready {
    pub tip: Tip,
    /// The link with the tip, with the number that the estimator uses.
    pub link: usize,
    pub size: f64,
    pub clearance: f64,
}

pub(crate) fn ready(model: &Mechanism) -> Result<Ready, TouchError> {
    let tip = far_end(model).ok_or(TouchError::NoTip)?;
    // The estimator counts the parts from the first one that moves.
    let link = tip.link.0.checked_sub(1).ok_or(TouchError::NoTip)?;
    let size = size(model, &tip);
    let clearance = (SURE * tip_uncertainty(model, &tip)).max(LEAST * size);
    if clearance.is_nan() || clearance > MOST * size {
        return Err(TouchError::TooUncertain);
    }
    Ok(Ready {
        tip,
        link,
        size,
        clearance,
    })
}

/// The part with the tip, when a run could move this machine. It says nothing about whether a
/// position over the surface exists; only a run finds that out.
pub fn tip_link(model: &Mechanism) -> Result<LinkId, TouchError> {
    ready(model).map(|ready| ready.tip.link)
}
