//! Joint numbers. A fact holds the numbers of the model. The calculation uses the numbers of
//! its fit. `to_mechanism` gives joint `j` of the fit the number `j` in the model, so the two
//! agree for one answer. A new answer can number the joints in another way, and then the motor
//! that drives a joint tells which one it is.

use super::facts::{Fact, Facts};
use estimator::{
    AxisRelation, MeasuredLength, OutsideEvidence, RelationKind, TouchedMark, TouchedSurface,
    Verdict, Verdicts,
};
use mechanism::{JointId, Mechanism, MotorAddress};
use protocol::Relation;

/// The motor that drives a joint of the model.
pub fn motor_of(model: &Mechanism, joint: usize) -> Option<&MotorAddress> {
    let terms = model.actuation.terms.iter();
    let mut own = terms.filter(|term| term.joint == JointId(joint));
    own.next().map(|term| &term.motor)
}

/// The lowest and the highest position of each motor, from the known ends of the joints that a
/// motor drives alone. Infinite for the others.
pub fn motor_ranges(model: &Mechanism, motors: &[String]) -> Vec<[f64; 2]> {
    let mut ranges = vec![[f64::NEG_INFINITY, f64::INFINITY]; motors.len()];
    let joints = model.joints.iter().enumerate();
    for (joint, range) in joints.filter_map(|(j, joint)| {
        let range = &joint.range;
        range.is_known().then_some((JointId(j), range.value))
    }) {
        let ends = range.map(|end| model.actuation.motor_goal(joint, end));
        let [Some((motor, one)), Some((_, other))] = ends else {
            continue;
        };
        if let Some(at) = motors.iter().position(|name| *name == motor.0) {
            let [low, high] = ranges[at];
            ranges[at] = [low.max(one.min(other)), high.min(one.max(other))];
        }
    }
    ranges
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

/// The millimeters of one unit of the model, from its size or else from a length that the
/// person measured. `None` when neither is known.
pub fn millimeters_per_unit(model: &Mechanism, facts: &Facts) -> Option<f64> {
    if let Some(scale) = &model.millimeters_per_unit {
        return Some(scale.value);
    }
    let apart = model.measurable_distances();
    facts.iter().find_map(|(_, fact)| match fact {
        Fact::Length {
            joints: [a, b],
            millimeters,
            ..
        } => apart.iter().find_map(|&([c, d], distance)| {
            let same = [c.0, d.0] == [*a, *b] || [c.0, d.0] == [*b, *a];
            (same && distance > 0.0).then(|| millimeters / distance)
        }),
        _ => None,
    })
}

/// The facts in the form of the calculation, and their numbers in the order of the verdicts.
/// `millimeters_per_unit` turns the error of contacts into millimeters. Without any length the
/// calculation does not read it.
pub fn evidence(facts: &Facts, millimeters_per_unit: Option<f64>) -> (OutsideEvidence, Vec<u32>) {
    let mut evidence = OutsideEvidence::default();
    let [mut lengths, mut marks, mut relations] = [vec![], vec![], vec![]];
    let mut surfaces = vec![];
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
            Fact::Table {
                joint,
                contacts,
                error,
            } => {
                surfaces.push(id);
                evidence.surfaces.push(TouchedSurface {
                    link: *joint,
                    touches: contacts.clone(),
                    error: *error * millimeters_per_unit.unwrap_or(1.0),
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
    let order = [lengths, marks, surfaces, relations].concat();
    (evidence, order)
}

/// Each verdict with the number of its fact. `order` is the second answer of `evidence`.
pub fn in_order(verdicts: Verdicts, order: &[u32]) -> Vec<(u32, Verdict)> {
    let all = verdicts.lengths.into_iter();
    let all = all.chain(verdicts.marks).chain(verdicts.surfaces);
    let all = all.chain(verdicts.relations);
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
    fn known_ends_become_ends_of_the_motors() {
        let mut arm = sim::random_arm(3, 3).mechanism;
        for joint in &mut arm.joints {
            joint.range = mechanism::Learned::estimated([-0.5, 1.0], 0.0);
        }
        arm.joints[1].range = mechanism::Learned::unknown([-0.5, 1.0], "not found");
        arm.actuation.terms[0].ratio = -1.0;
        arm.actuation.joint_offsets.clear();
        arm.actuation.joint_offsets.insert(JointId(0), 0.2);
        let motors = arm.actuation.terms.iter().map(|term| term.motor.0.clone());
        let ranges = motor_ranges(&arm, &motors.collect::<Vec<_>>());
        let near = |a: f64, b: f64| (a - b).abs() < 1e-9;
        assert!(
            near(ranges[0][0], -0.8) && near(ranges[0][1], 0.7),
            "{ranges:?}"
        );
        assert_eq!(ranges[1], [f64::NEG_INFINITY, f64::INFINITY]);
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
        let table = facts.set_table(Fact::Table {
            joint: 2,
            contacts: vec![vec![0.0]],
            error: 0.002,
        });
        let (evidence, order) = evidence(&facts, Some(1000.0));
        assert_eq!((evidence.lengths.len(), evidence.relations.len()), (1, 1));
        assert_eq!(evidence.surfaces[0].error, 2.0);
        assert_eq!(order, [length, table, relation]);
        let verdicts = Verdicts {
            lengths: vec![Verdict::Unusable("a".into())],
            relations: vec![Verdict::Unusable("b".into())],
            surfaces: vec![Verdict::Unusable("c".into())],
            ..Verdicts::default()
        };
        let back = in_order(verdicts, &order);
        assert_eq!(back[1], (table, Verdict::Unusable("c".into())));
        assert_eq!(back[2], (relation, Verdict::Unusable("b".into())));
    }
}
