//! Facts about the machine that do not come from the pictures, and what the calculation made of
//! them. The program can collect them itself, for example when it touches a table, and a person
//! can measure them by hand.
//!
//! These types only carry data between the caller and `refine_with`. All joints have the
//! numbers of `Structure`, and a link has the number of the joint that moves it. A fact about
//! two joints holds at the reference pose. For two neighboring joints it holds in every pose.

use serde::{Deserialize, Serialize};

/// All facts from outside the pictures. Every list may be empty.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct OutsideEvidence {
    pub lengths: Vec<MeasuredLength>,
    pub marks: Vec<TouchedMark>,
    pub surfaces: Vec<TouchedSurface>,
    pub relations: Vec<AxisRelation>,
}

/// The distance between the axes of two turning joints, measured with a ruler.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MeasuredLength {
    pub joints: [usize; 2],
    pub millimeters: f64,
    /// One standard deviation of the measurement, in millimeters.
    pub error: f64,
}

/// One fixed place that the same spot of a link touched in several poses. Neither the place nor
/// the spot has to be known.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TouchedMark {
    /// The link with the spot.
    pub link: usize,
    /// The positions of all motors at each touch, as in `Observations::motors`.
    pub touches: Vec<Vec<f64>>,
    /// The usual distance between the spot and the place at a touch, in millimeters.
    pub error: f64,
}

/// One flat surface, for example a table, that the same spot of a link touched at several
/// places. Neither the surface nor the spot has to be known. The arm must touch from different
/// directions and at least seven times.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TouchedSurface {
    /// The link with the spot.
    pub link: usize,
    /// The positions of all motors at each touch, as in `Observations::motors`.
    pub touches: Vec<Vec<f64>>,
    /// The usual distance between the spot and the surface at a touch, in millimeters.
    pub error: f64,
}

/// How the axes of two joints lie to each other.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AxisRelation {
    pub joints: [usize; 2],
    pub kind: RelationKind,
    /// One standard deviation: degrees for an angle, and a share of the size of the machine for
    /// axes that meet. `None` stands for the usual value of the kind.
    #[serde(default)]
    pub tolerance: Option<f64>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum RelationKind {
    /// The axes point the same way or opposite ways.
    Parallel,
    /// The directions of the axes are at 90 degrees. The axes need not meet.
    RightAngle,
    /// The lines of the axes cross at one place.
    Meeting,
}

/// The usual error of an angle between two axes in a manufactured machine, in degrees.
pub(crate) const USUAL_ANGLE: f64 = 0.2;
/// The usual error of a place as a share of the size of the machine: 2 mm on an arm of 400 mm.
/// It serves axes that meet, and touches when no length gives the scale.
pub(crate) const USUAL_SHARE: f64 = 0.005;

impl AxisRelation {
    /// Returns a relation with the usual tolerance of its kind.
    pub fn new(joints: [usize; 2], kind: RelationKind) -> Self {
        Self {
            joints,
            kind,
            tolerance: None,
        }
    }

    /// Returns the tolerance in degrees or as a share of the size.
    pub(crate) fn tolerance(&self) -> f64 {
        self.tolerance.unwrap_or(match self.kind {
            RelationKind::Meeting => USUAL_SHARE,
            RelationKind::Parallel | RelationKind::RightAngle => USUAL_ANGLE,
        })
    }
}

/// The unit of a misfit.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Unit {
    Millimeters,
    Degrees,
    /// A share of the size of the machine, which is about the distance from its middle to its
    /// farthest point.
    ShareOfSize,
}

/// How far a fact is from the calculated machine. It is never negative. For a mark or a
/// surface it belongs to the worst touch.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Misfit {
    pub amount: f64,
    pub unit: Unit,
}

/// What the calculation made of one fact.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Verdict {
    /// The fact was used. `left_out` holds the numbers of single touches that did not fit to the
    /// others and were not used. It is empty for facts without touches.
    Fits {
        misfit: Misfit,
        left_out: Vec<usize>,
    },
    /// The fact contradicts the pictures or the other facts, so the answer does not use it.
    DoesNotFit(Misfit),
    /// With the fact, joints that the pictures show well would be in doubt, so the answer does
    /// not use it. Either the fact is wrong, or the pictures are too poor to judge it.
    Unsettles(Misfit),
    /// The fact says nothing that can be used, for the given reason.
    Unusable(String),
}

/// One verdict for each fact, in the order of the lists in `OutsideEvidence`.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Verdicts {
    pub lengths: Vec<Verdict>,
    pub marks: Vec<Verdict>,
    pub surfaces: Vec<Verdict>,
    pub relations: Vec<Verdict>,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn missing_parts_of_a_file_count_as_empty_or_usual() {
        let text = r#"{"relations": [{"joints": [1, 2], "kind": "Parallel"}]}"#;
        let evidence: OutsideEvidence = serde_json::from_str(text).unwrap();
        assert!(evidence.lengths.is_empty() && evidence.marks.is_empty());
        assert_eq!(evidence.relations[0].tolerance(), USUAL_ANGLE);
        let meeting = AxisRelation::new([0, 1], RelationKind::Meeting);
        assert_eq!(meeting.tolerance(), USUAL_SHARE);
    }
}
