//! The weighing of the parts: what it needs, how it runs and what it reports.

pub mod check;
pub mod job;
pub mod report;

use protocol::{SegmentWeight, Weighing};
use std::sync::mpsc::Sender;
use weights::Weights;

/// What the job tells the control loop.
pub enum Told {
    /// The measurement of this motor's joint begins.
    Motor(usize),
    /// The job waits for a person, or no longer.
    Ask(Option<bool>),
    Segment(SegmentWeight),
    /// Boxed, because the weights are much larger than the other news.
    Ended(Result<Box<Found>, String>),
}

/// What a finished weighing found.
pub struct Found {
    pub report: Weighing,
    pub weights: Weights,
}

/// A weighing that runs.
pub struct Running {
    pub joint: Option<usize>,
    pub ask: Option<bool>,
    /// Takes the answers of the person to the job. Dropping it ends a wait.
    pub answers: Sender<bool>,
}

#[derive(Default)]
pub struct State {
    pub running: Option<Running>,
    /// What the last weighing of this run of the program found.
    pub report: Option<Weighing>,
}
