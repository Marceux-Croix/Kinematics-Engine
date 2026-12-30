//! What goes into the calculation: the readings and what is known before them.

use mechanism::{LinkId, Mechanism};
use nalgebra::{Point3, Vector3};

/// The direction against gravity in the root frame of the model, and how well it is known.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Up {
    pub direction: Vector3<f64>,
    /// Standard deviation of the direction, in radians. 0 means exact.
    pub deviation: f64,
}

/// A weight that a person fastened to a part for some of the readings.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct KnownWeight {
    pub link: LinkId,
    /// Its center in the frame of the link, in the length unit of the model.
    pub point: Point3<f64>,
    pub kilograms: f64,
}

/// What was read, for one motor in one position.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Reading {
    /// Load at rest as a fraction of rated torque: the middle of the value after coming from
    /// below and after coming from above.
    Load(f64),
    /// Torque against gravity at the motor, in newton meters. In the length unit of the model
    /// when the model has no size.
    Torque(f64),
}

/// One reading of the torque that gravity asks of one motor.
#[derive(Clone, Debug, PartialEq)]
pub struct Sample {
    /// Position of every joint of the model, in radians or length units.
    pub joints: Vec<f64>,
    /// Number of the motor in `Mechanism::actuators`.
    pub motor: usize,
    pub reading: Reading,
    /// Standard deviation of the value of `reading`, in its own unit.
    pub deviation: f64,
    /// Whether the known weight was on the machine.
    pub weighted: bool,
}

/// What is known before the readings.
#[derive(Clone, Debug)]
pub struct Setup<'a> {
    pub mechanism: &'a Mechanism,
    pub up: Up,
    /// Rated torque of each motor in newton meters, where a maker states it. Empty when none
    /// is known.
    pub rated_torque: Vec<Option<f64>>,
    pub weight: Option<KnownWeight>,
}
