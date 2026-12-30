//! A learned value with its uncertainty and status.

use serde::{Deserialize, Serialize};

/// How far a learned value can be trusted.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Status {
    /// Not learned. The value is only a placeholder.
    Unknown,
    /// Calculated from measurements, with no separate check.
    Estimated,
    /// Calculated and then confirmed by a check.
    Verified,
}

/// A learned value with its uncertainty and status. `deviation` is one standard
/// deviation (the typical size of the error), in the natural unit of the value
/// (radians for directions and angles, length units for positions). `None` means that the error is
/// not known, or that the value is a choice and has no such error. Zero means exact.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Learned<T> {
    pub value: T,
    pub deviation: Option<f64>,
    pub status: Status,
    /// Why the value is unknown or uncertain, in words for the user.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
}

impl<T> Learned<T> {
    /// Makes a value that is not known. `placeholder` fills the value field, and `reason`
    /// tells the user why.
    pub fn unknown(placeholder: T, reason: impl Into<String>) -> Self {
        Self {
            value: placeholder,
            deviation: None,
            status: Status::Unknown,
            reason: Some(reason.into()),
        }
    }

    /// Makes an estimated value with the given standard deviation.
    pub fn estimated(value: T, deviation: f64) -> Self {
        Self {
            value,
            deviation: Some(deviation),
            status: Status::Estimated,
            reason: None,
        }
    }

    /// Makes an estimated value whose error is not known, or that has none, such as a choice
    /// between two kinds.
    pub fn without_deviation(value: T) -> Self {
        Self {
            value,
            deviation: None,
            status: Status::Estimated,
            reason: None,
        }
    }

    /// Makes a checked value with the given standard deviation.
    pub fn verified(value: T, deviation: f64) -> Self {
        Self {
            status: Status::Verified,
            ..Self::estimated(value, deviation)
        }
    }

    /// Returns whether the value is estimated or verified, not a placeholder.
    pub fn is_known(&self) -> bool {
        self.status != Status::Unknown
    }
}
