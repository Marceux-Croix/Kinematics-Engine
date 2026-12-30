//! What a run gives back.

use crate::TouchError;
use estimator::TouchedSurface;
use thiserror::Error;

/// One contact of the tip with the surface.
#[derive(Clone, Debug, PartialEq)]
pub struct Contact {
    /// The positions of all motors, in the order of the motors in the model.
    pub motors: Vec<f64>,
    /// Height of the tip in the model, in the length unit of the model.
    pub height: f64,
    /// How far the two touches at this place are apart in height, in the same unit.
    pub repeat: f64,
}

/// Why one contact gave nothing.
#[derive(Clone, Copy, Debug, Error, PartialEq, Eq)]
pub enum Problem {
    #[error("there is no free way to this place")]
    NoWay,
    #[error("the tip met nothing, even below the height of the other contacts")]
    NothingThere,
    #[error("the tip met something above the surface")]
    SomethingOnIt,
    #[error("the second touch was at another height than the first")]
    Unsteady,
}

/// A planned contact that failed, with its number in the plan.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Failed {
    pub number: usize,
    pub problem: Problem,
}

/// The result of a run. The contacts that were made before an early end stay valid.
#[derive(Clone, Debug, PartialEq)]
pub struct Report {
    pub contacts: Vec<Contact>,
    pub failed: Vec<Failed>,
    /// Why the run ended early. The machine then holds the position where it stopped.
    pub ended: Option<TouchError>,
    /// The link that touched, with the number that the estimator uses.
    pub(crate) link: usize,
    /// The usual error of a contact, in the length unit of the model.
    pub(crate) error: f64,
}

impl Report {
    /// Returns the contacts as evidence for `estimator::refine_with`. `millimeters_per_unit` is
    /// the scale of the model. Without a known length any positive number serves, because the
    /// estimator then uses a share of the size of the machine as the error.
    pub fn surface(&self, millimeters_per_unit: f64) -> TouchedSurface {
        TouchedSurface {
            link: self.link,
            touches: self
                .contacts
                .iter()
                .map(|contact| contact.motors.clone())
                .collect(),
            error: self.error * millimeters_per_unit,
        }
    }
}
