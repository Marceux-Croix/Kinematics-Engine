//! The optional helps: facts that a person gives, what the calculation made of them, and the
//! one thing to do next. Joints have the numbers of the model, counted from zero.

use serde::{Deserialize, Serialize};

/// How the axes of two joints lie to each other.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Relation {
    Parallel,
    RightAngle,
    Meeting,
}

/// One fact as the report shows it. In JSON the field `kind` names the variant.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum FactShape {
    Length {
        joints: [usize; 2],
        millimeters: f64,
        /// The usual error of the ruler, in millimeters.
        error: f64,
    },
    Relation {
        joints: [usize; 2],
        relation: Relation,
        /// Degrees, or a share of the size for `meeting`. `None` is the usual value.
        tolerance: Option<f64>,
    },
    /// Contacts of the tip with a table, which the program made itself.
    Table {
        /// The joint that moves the part with the tip.
        joint: usize,
        /// Number of contacts.
        contacts: usize,
    },
    Mark {
        /// The joint that moves the part with the touching spot.
        joint: usize,
        /// Number of touches so far.
        touches: usize,
        /// The usual error of a touch, in millimeters.
        error: f64,
    },
}

/// Whether a fact is used.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FactStatus {
    /// The calculation has not looked at it yet.
    Waiting,
    Used,
    NotUsed,
}

/// One fact with its number and its verdict.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FactReport {
    /// Names the fact in `remove_fact` and `add_touch`.
    pub id: u32,
    #[serde(flatten)]
    pub fact: FactShape,
    pub status: FactStatus,
    /// The verdict in plain words.
    pub text: String,
}

/// What to do next. In JSON the field `kind` names the variant.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Step {
    #[default]
    Nothing,
    /// Send `look_at_joint`.
    LookAtJoint { joint: usize },
    /// Send `touch_table`, after a person confirmed that only the table is near the machine.
    TouchTable,
    /// Send `add_length`.
    MeasureLength { joints: [usize; 2] },
    /// Send `add_touch` in two or more positions.
    TouchMark { joint: usize },
    /// Send `add_relation`, when the person knows one.
    StateRelation { joints: [usize; 2] },
}

/// The one advice, with its words for the user.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Advice {
    #[serde(flatten)]
    pub step: Step,
    pub text: String,
}

/// The state of the helps, a part of `Hello`.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Helps {
    /// Whether the helps can be used.
    pub available: bool,
    /// Why not.
    pub reason: Option<String>,
    /// Whether the machine is calculated again now.
    pub working: bool,
    pub facts: Vec<FactReport>,
    pub advice: Advice,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn facts_and_advice_have_flat_names() {
        let fact = FactReport {
            id: 3,
            fact: FactShape::Mark {
                joint: 2,
                touches: 4,
                error: 1.0,
            },
            status: FactStatus::NotUsed,
            text: "no".into(),
        };
        let json = serde_json::to_string(&fact).unwrap();
        assert_eq!(
            json,
            r#"{"id":3,"kind":"mark","joint":2,"touches":4,"error":1.0,"status":"not_used","text":"no"}"#
        );
        assert_eq!(serde_json::from_str::<FactReport>(&json).unwrap(), fact);
        let advice = Advice {
            step: Step::LookAtJoint { joint: 1 },
            text: "look".into(),
        };
        let json = serde_json::to_string(&advice).unwrap();
        assert_eq!(json, r#"{"kind":"look_at_joint","joint":1,"text":"look"}"#);
        assert_eq!(serde_json::from_str::<Advice>(&json).unwrap(), advice);
    }
}
