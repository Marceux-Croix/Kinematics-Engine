//! Checks each measured fact against the machine as it is known so far, and prepares it for the
//! calculation. A fact that says nothing usable gets a reason in words for the user.

use crate::{
    Fit, Observations,
    axis_gap::AxisPair,
    fact::{AngleKind, Fact},
    outside_evidence::{AxisRelation, MeasuredLength, OutsideEvidence, RelationKind},
    touched_surface::too_little,
    touches::Touches,
    yardstick::Yardstick,
};

const NO_JOINT: &str = "the machine has no such joint";
const SAME_JOINT: &str = "a joint cannot be compared with itself";
const NOT_SEEN: &str = "the camera did not see this part well enough yet";
const NO_LINE: &str = "a sliding joint has a direction but no line to measure from";
const NOT_POSITIVE: &str = "the measured value and its error must be more than zero";
const NO_TOLERANCE: &str = "the tolerance must be more than zero";
const FEW_TOUCHES: &str = "the contacts must be in at least two different positions";
const WRONG_MOTORS: &str = "each touch needs the position of every motor";

/// Returns for each fact its form for the calculation, or why it cannot be used. The lengths come
/// first, then the marks, the surfaces and the relations.
pub(crate) fn usable_facts(
    evidence: &OutsideEvidence,
    fit: &Fit,
    seen: &Observations,
) -> Vec<Result<Fact, &'static str>> {
    let lengths = evidence
        .lengths
        .iter()
        .map(|length| length_fact(length, evidence, fit));
    let marks = evidence.marks.iter().map(|mark| {
        let touches = touches(mark.link, &mark.touches, mark.error, fit, seen)?;
        Ok(Fact::Mark {
            touches,
            error: mark.error,
        })
    });
    let yardstick = Yardstick::new(fit);
    let surfaces = evidence.surfaces.iter().map(|surface| {
        let touches = touches(surface.link, &surface.touches, surface.error, fit, seen)?;
        let yardstick = yardstick.as_ref().ok_or(NO_LINE)?;
        surface_fact(touches, surface.error, fit, yardstick)
    });
    let relations = evidence.relations.iter().map(|one| relation_fact(one, fit));
    let touched = marks.chain(surfaces).map(|fact| {
        fact.map(|mut fact: Fact| {
            if let Some(yardstick) = &yardstick {
                fact.find_still(fit, yardstick);
            }
            fact
        })
    });
    lengths.chain(touched).chain(relations).collect()
}

fn is_positive(number: f64) -> bool {
    number.is_finite() && number > 0.0
}

/// Checks that both joints exist and were calculated, and, when a line is needed, that they turn.
fn check_joints(fit: &Fit, joints: [usize; 2], needs_lines: bool) -> Result<(), &'static str> {
    if joints.iter().any(|&joint| joint >= fit.screws.len()) {
        Err(NO_JOINT)
    } else if joints[0] == joints[1] {
        Err(SAME_JOINT)
    } else if joints.iter().any(|&joint| !is_seen(fit, joint)) {
        Err(NOT_SEEN)
    } else if needs_lines && joints.iter().any(|&joint| fit.screws[joint].slides()) {
        Err(NO_LINE)
    } else {
        Ok(())
    }
}

/// Returns whether the joint and all joints that carry it were calculated.
fn is_seen(fit: &Fit, joint: usize) -> bool {
    fit.structure.chain(joint).iter().all(|&j| fit.solved[j])
}

fn length_fact(
    length: &MeasuredLength,
    evidence: &OutsideEvidence,
    fit: &Fit,
) -> Result<Fact, &'static str> {
    if !is_positive(length.millimeters) || !is_positive(length.error) {
        return Err(NOT_POSITIVE);
    }
    check_joints(fit, length.joints, true)?;
    let [a, b] = length.joints;
    let said_parallel = evidence.relations.iter().any(|relation| {
        relation.kind == RelationKind::Parallel
            && (relation.joints == [a, b] || relation.joints == [b, a])
    });
    Ok(Fact::Length {
        axes: AxisPair::new(fit, length.joints, said_parallel),
        millimeters: length.millimeters,
        error: length.error,
    })
}

/// Returns the touches of a mark or a surface when they are complete and not all alike.
fn touches(
    link: usize,
    poses: &[Vec<f64>],
    error: f64,
    fit: &Fit,
    seen: &Observations,
) -> Result<Touches, &'static str> {
    if !is_positive(error) {
        return Err(NOT_POSITIVE);
    }
    if link >= fit.screws.len() {
        return Err(NO_JOINT);
    }
    if !is_seen(fit, link) {
        return Err(NOT_SEEN);
    }
    let is_whole = |pose: &Vec<f64>| {
        pose.len() == seen.motor_count() && pose.iter().all(|position| position.is_finite())
    };
    if !poses.iter().all(is_whole) {
        return Err(WRONG_MOTORS);
    }
    if poses.len() < 2 {
        return Err(FEW_TOUCHES);
    }
    let touches = Touches::new(fit, link, &seen.motors[0], poses);
    match touches.are_different(fit) {
        true => Ok(touches),
        false => Err(FEW_TOUCHES),
    }
}

fn surface_fact(
    touches: Touches,
    error: f64,
    fit: &Fit,
    yardstick: &Yardstick,
) -> Result<Fact, &'static str> {
    let links = touches.links(fit);
    let (usual, size) = (yardstick.anchor(fit, touches.link), yardstick.size(fit));
    let fact = Fact::surface(touches, error, fit, yardstick);
    let spot = match &fact {
        Fact::Surface { spot, .. } => usual + spot * size,
        _ => usual,
    };
    too_little(&links, spot, size).map_or(Ok(fact), Err)
}

fn relation_fact(relation: &AxisRelation, fit: &Fit) -> Result<Fact, &'static str> {
    if !is_positive(relation.tolerance()) {
        return Err(NO_TOLERANCE);
    }
    let kind = AngleKind::of(relation.kind);
    check_joints(fit, relation.joints, kind.is_none())?;
    Ok(match kind {
        Some(kind) => Fact::Angle {
            joints: relation.joints,
            kind,
            error: relation.tolerance().to_radians(),
        },
        None => Fact::Meeting {
            axes: AxisPair::new(fit, relation.joints, false),
            error: relation.tolerance(),
        },
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        outside_evidence::TouchedMark,
        test_arm::{JOINTS, arm},
    };
    use mechanism::JointKind;

    fn reason(evidence: OutsideEvidence, fit: &Fit) -> Option<&'static str> {
        let seen = Observations {
            motors: vec![vec![0.0; JOINTS]],
            ..Default::default()
        };
        usable_facts(&evidence, fit, &seen).remove(0).err()
    }

    fn length(joints: [usize; 2], millimeters: f64) -> OutsideEvidence {
        OutsideEvidence {
            lengths: vec![MeasuredLength {
                joints,
                millimeters,
                error: 1.0,
            }],
            ..Default::default()
        }
    }

    fn mark(link: usize, touches: Vec<Vec<f64>>) -> OutsideEvidence {
        OutsideEvidence {
            marks: vec![TouchedMark {
                link,
                touches,
                error: 1.0,
            }],
            ..Default::default()
        }
    }

    #[test]
    fn lengths_need_two_turning_joints_that_were_seen() {
        let mut fit = arm();
        assert_eq!(reason(length([1, 2], 150.0), &fit), None);
        assert_eq!(reason(length([1, 2], 0.0), &fit), Some(NOT_POSITIVE));
        assert_eq!(reason(length([1, 1], 9.0), &fit), Some(SAME_JOINT));
        assert_eq!(reason(length([1, 9], 9.0), &fit), Some(NO_JOINT));
        fit.screws[2].kind = JointKind::Sliding;
        assert_eq!(reason(length([1, 2], 9.0), &fit), Some(NO_LINE));
        fit.solved[0] = false;
        assert_eq!(reason(length([1, 2], 9.0), &fit), Some(NOT_SEEN));
    }

    #[test]
    fn marks_need_whole_and_different_poses() {
        let fit = arm();
        let poses = |turns: &[f64]| turns.iter().map(|turn| vec![*turn; JOINTS]).collect();
        assert_eq!(reason(mark(4, poses(&[0.1, 0.2])), &fit), None);
        assert_eq!(reason(mark(4, poses(&[0.1])), &fit), Some(FEW_TOUCHES));
        assert_eq!(reason(mark(4, poses(&[0.1, 0.1])), &fit), Some(FEW_TOUCHES));
        assert_eq!(
            reason(mark(4, vec![vec![0.1]; 2]), &fit),
            Some(WRONG_MOTORS)
        );
        assert_eq!(reason(mark(5, poses(&[0.1, 0.2])), &fit), Some(NO_JOINT));
    }

    #[test]
    fn a_relation_needs_a_real_tolerance() {
        let mut relation = AxisRelation::new([1, 2], RelationKind::Parallel);
        let with = |relation: &AxisRelation| OutsideEvidence {
            relations: vec![relation.clone()],
            ..Default::default()
        };
        assert_eq!(reason(with(&relation), &arm()), None);
        relation.tolerance = Some(0.0);
        assert_eq!(reason(with(&relation), &arm()), Some(NO_TOLERANCE));
    }
}
