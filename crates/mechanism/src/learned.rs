//! A learned value with its uncertainty and status.

use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Status {
    Unknown,
    Estimated,
    Verified,
}

/// `deviation` is one standard deviation, in the natural unit of the value
/// (radians for directions and angles, length units for positions).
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
    pub fn unknown(placeholder: T, reason: impl Into<String>) -> Self {
        Self {
            value: placeholder,
            deviation: None,
            status: Status::Unknown,
            reason: Some(reason.into()),
        }
    }

    pub fn estimated(value: T, deviation: f64) -> Self {
        Self {
            value,
            deviation: Some(deviation),
            status: Status::Estimated,
            reason: None,
        }
    }

    pub fn verified(value: T, deviation: f64) -> Self {
        Self {
            status: Status::Verified,
            ..Self::estimated(value, deviation)
        }
    }

    pub fn is_known(&self) -> bool {
        self.status != Status::Unknown
    }
}
