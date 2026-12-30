//! Joint numbers. A fact holds the numbers of the model. The calculation uses the numbers of
//! its fit. `to_mechanism` gives joint `j` of the fit the number `j` in the model, so the two
//! agree for one answer. A new answer can number the joints in another way, and then the motor
//! that drives a joint tells which one it is.

use super::facts::{Fact, Facts};
use estimator::{
    AxisRelation, MeasuredLength, OutsideEvidence, RelationKind, TouchedMark, Verdict, Verdicts,
};
use mechanism::{JointId, Mechanism, MotorAddress};
use protocol::Relation;

/// The motor that drives a joint of the model.
pub fn motor_of(model: &Mechanism, joint: usize) -> Option<&MotorAddress> {
    let terms = model.actuation.terms.iter();
    let mut own = terms.filter(|term| term.joint == JointId(joint));
    own.next().map(|term| &term.motor)
}

/// The number in `new` of the joint with number `joint` in `old`. A joint without a motor
/// keeps its number only when both models have as many joints.
pub fn number_in(old: &Mechanism, new: &Mechanism, joint: usize) -> Option<usize> {
    let Some(motor) = motor_of(old, joint) else {
        return (old.joints.len() == new.joints.len() && joint < new.joints.len()).then_some(joint);
    };
    // Several joints of one motor keep their order.
    let shared = |model: &Mechanism| {
        let joints = 0..model.joints.len();
        joints
            .filter(|&j| motor_of(model, j) == Some(motor))
            .collect::<Vec<_>>()
    };
    let rank = shared(old).iter().position(|&j| j == joint)?;
    shared(new).get(rank).copied()
}

/// The facts in the form of the calculation, and their numbers in the order of the verdicts.
pub fn evidence(facts: &Facts) -> (OutsideEvidence, Vec<u32>) {
    let mut evidence = OutsideEvidence::default();
    let [mut lengths, mut marks, mut relations] = [vec![], vec![], vec![]];
    for (id, fact) in facts.iter() {
        match fact {
            Fact::Length {
                joints,
                millimeters,
                error,
            } => {
                lengths.push(id);
                evidence.lengths.push(MeasuredLength {
                    joints: *joints,
                    millimeters: *millimeters,
                    error: *error,
                });
            }
            Fact::Mark {
                joint,
                touches,
                error,
            } => {
                marks.push(id);
                evidence.marks.push(TouchedMark {
                    link: *joint,
                    touches: touches.clone(),
                    error: *error,
                });
            }
            Fact::Relation {
                joints,
                relation,
                tolerance,
            } => {
                relations.push(id);
                evidence.relations.push(AxisRelation {
                    joints: *joints,
                    kind: match relation {
                        Relation::Parallel => RelationKind::Parallel,
                        Relation::RightAngle => RelationKind::RightAngle,
                        Relation::Meeting => RelationKind::Meeting,
                    },
                    tolerance: *tolerance,
                });
            }
        }
    }
    // The order of `Verdicts`, which `in_order` reads.
    let order = [lengths, marks, relations].concat();
    (evidence, order)
}

/// Each verdict with the number of its fact. `order` is the second answer of `evidence`.
pub fn in_order(verdicts: Verdicts, order: &[u32]) -> Vec<(u32, Verdict)> {
    let all = verdicts.lengths.into_iter();
    let all = all.chain(verdicts.marks).chain(verdicts.relations);
    order.iter().copied().zip(all).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use estimator::{find_structure, fit, to_mechanism};

    #[test]
    fn the_model_numbers_the_joints_as_the_fit_does() {
        let (seen, design) = crate::helps::test_data::seen(3, 3);
        let structure = find_structure(&seen, 0.4);
        let answer = fit(&seen, &structure, 0.4).unwrap();
        let names: Vec<_> = (0..3).map(|m| MotorAddress(m.to_string())).collect();
        let model = to_mechanism(&answer, &seen, &names);
        assert_eq!(model.joints.len(), answer.structure.drives.len());
        for (motor, name) in names.iter().enumerate() {
            let joint = answer.structure.joint_of(motor).unwrap();
            assert_eq!(motor_of(&model, joint), Some(name));
        }
        assert_eq!(design.mechanism.joints.len(), 3);
    }

    #[test]
    fn a_joint_is_found_again_by_its_motor() {
        let old = sim::design_by_name("desktop").unwrap().mechanism;
        let mut new = old.clone();
        for term in &mut new.actuation.terms {
            term.joint = JointId(match term.joint.0 {
                0 => 1,
                1 => 0,
                other => other,
            });
        }
        assert_eq!(number_in(&old, &new, 0), Some(1));
        assert_eq!(number_in(&old, &new, 2), Some(2));
    }

    #[test]
    fn verdicts_come_back_to_their_facts() {
        let mut facts = Facts::default();
        let relation = facts.add(Fact::Relation {
            joints: [0, 1],
            relation: Relation::Parallel,
            tolerance: None,
        });
        let length = facts.set_length([0, 1], 10.0, 1.0);
        let (evidence, order) = evidence(&facts);
        assert_eq!((evidence.lengths.len(), evidence.relations.len()), (1, 1));
        assert_eq!(order, [length, relation]);
        let verdicts = Verdicts {
            lengths: vec![Verdict::Unusable("a".into())],
            relations: vec![Verdict::Unusable("b".into())],
            ..Verdicts::default()
        };
        let back = in_order(verdicts, &order);
        assert_eq!(back[1], (relation, Verdict::Unusable("b".into())));
    }
}
