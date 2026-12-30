//! The one thing to do next for a joint that stays unknown.

use mechanism::{JointKind, Mechanism};
use protocol::{Advice, Step};
use std::collections::BTreeSet;

use super::{
    facts::{Fact, Facts},
    numbers::motor_of,
};

/// A length between two axes that lie nearer than this share of the size says little.
const TOO_NEAR: f64 = 0.05;

/// What the advice depends on.
pub struct State<'a> {
    pub model: &'a Mechanism,
    /// Whether a recording is stored, without which no help works.
    pub recording: bool,
    /// The motors whose joints were already looked at again.
    pub looked: &'a BTreeSet<String>,
    /// Whether the program may try the table: it knows the free space and has not tried yet.
    pub may_touch: bool,
    pub facts: &'a Facts,
}

fn say(step: Step, text: String) -> Advice {
    Advice { step, text }
}

/// First what the program does by itself (a second look, then touches of the table), then what
/// a person can give: a mark, lengths and relations.
pub fn advise(state: &State) -> Advice {
    let model = state.model;
    let doubtful: Vec<usize> = (0..model.joints.len())
        .filter(|&j| !model.joints[j].axis.is_known())
        .collect();
    let name = |j: usize| model.joints[j].name.clone();
    if doubtful.is_empty() {
        return say(Step::Nothing, "All joints are known.".into());
    }
    if !state.recording {
        let words = "Some joints are not known. Learn the machine again to use the helps.";
        return say(Step::Nothing, words.into());
    }
    let unlooked = doubtful
        .iter()
        .copied()
        .find(|&j| motor_of(model, j).is_some_and(|motor| !state.looked.contains(&motor.0)));
    if let Some(joint) = unlooked {
        let words = format!("Look again at {}. The machine moves.", name(joint));
        return say(Step::LookAtJoint { joint }, words);
    }
    if state.may_touch
        && let Some(&joint) = touchable(model, &doubtful).first()
    {
        let words = format!(
            "Touch the table. The machine moves and finds out more about {}.",
            name(joint)
        );
        return say(Step::TouchTable, words);
    }
    let marked = |joint: usize| {
        let mut all = state.facts.iter();
        all.any(|(_, f)| matches!(f, Fact::Mark { joint: j, touches, .. } if *j == joint && touches.len() > 1))
    };
    if let Some(&joint) = doubtful.iter().find(|&&j| !marked(j)) {
        let words = format!(
            "Touch one fixed mark with the same spot of the part that {} moves, in several positions.",
            name(joint)
        );
        return say(Step::TouchMark { joint }, words);
    }
    let pairs: Vec<[usize; 2]> = doubtful.iter().flat_map(|&j| neighbors(model, j)).collect();
    let measured = |pair: [usize; 2], length: bool| {
        state.facts.iter().any(|(_, fact)| match fact {
            Fact::Length { joints, .. } if length => same(*joints, pair),
            Fact::Relation { joints, .. } if !length => same(*joints, pair),
            _ => false,
        })
    };
    if let Some(&joints) = pairs
        .iter()
        .find(|&&pair| lies_apart(model, pair) && !measured(pair, true))
    {
        let [a, b] = joints.map(name);
        let words = format!("Measure the distance between the axes of {a} and {b}.");
        return say(Step::MeasureLength { joints }, words);
    }
    if let Some(&joints) = pairs.iter().find(|&&pair| !measured(pair, false)) {
        let [a, b] = joints.map(name);
        let words = format!("If you know how the axes of {a} and {b} lie to each other, say it.");
        return say(Step::StateRelation { joints }, words);
    }
    say(Step::Nothing, "No further help is known.".into())
}

/// The joints in doubt that move the tip, when the tip can be taken near a table. Only their
/// axes change where a contact is.
fn touchable(model: &Mechanism, doubtful: &[usize]) -> Vec<usize> {
    let Ok(mut link) = touch::tip_link(model) else {
        return vec![];
    };
    let mut carry = vec![];
    // A chain has at most as many steps as there are joints.
    for _ in 0..model.joints.len() {
        let Some(joint) = model.joints.iter().position(|joint| joint.child == link) else {
            break;
        };
        carry.push(joint);
        link = model.joints[joint].parent;
    }
    let mut doubtful: Vec<usize> = doubtful.to_vec();
    doubtful.retain(|joint| carry.contains(joint));
    doubtful
}

fn same([a, b]: [usize; 2], pair: [usize; 2]) -> bool {
    pair == [a, b] || pair == [b, a]
}

/// The turning joint and the turning joints next to it, carrier first.
fn neighbors(model: &Mechanism, joint: usize) -> Vec<[usize; 2]> {
    let turns = |j: usize| model.joints[j].kind.value == JointKind::Rotating;
    let own = &model.joints[joint];
    let carriers = (0..model.joints.len()).filter(|&j| model.joints[j].child == own.parent);
    let carried = (0..model.joints.len()).filter(|&j| model.joints[j].parent == own.child);
    let next = carriers
        .map(move |j| [j, joint])
        .chain(carried.map(move |j| [joint, j]));
    next.filter(|&[a, b]| turns(a) && turns(b)).collect()
}

/// Whether the origins of two neighboring joints lie apart enough to measure.
fn lies_apart(model: &Mechanism, [_, carried]: [usize; 2]) -> bool {
    let length = |j: usize| model.joints[j].origin.value.translation.vector.norm();
    let size: f64 = (0..model.joints.len()).map(length).sum();
    length(carried) > TOO_NEAR * size
}

#[cfg(test)]
mod tests {
    use super::*;
    use mechanism::Learned;

    fn model(doubtful: &[usize]) -> Mechanism {
        let mut model = sim::design_by_name("desktop").unwrap().mechanism;
        for &j in doubtful {
            let axis = model.joints[j].axis.value;
            model.joints[j].axis = Learned::unknown(axis, "not seen");
        }
        model
    }

    fn advice(model: &Mechanism, looked: &BTreeSet<String>, facts: &Facts) -> Step {
        advise(&State {
            model,
            recording: true,
            looked,
            may_touch: false,
            facts,
        })
        .step
    }

    #[test]
    fn nothing_when_all_joints_are_known() {
        let step = advice(&model(&[]), &BTreeSet::new(), &Facts::default());
        assert_eq!(step, Step::Nothing);
    }

    #[test]
    fn a_second_look_comes_first_then_the_table_mark_length_and_relation() {
        let model = model(&[2]);
        let (mut looked, mut facts) = (BTreeSet::new(), Facts::default());
        let with_table = |looked: &BTreeSet<String>, may_touch| {
            let facts = Facts::default();
            advise(&State {
                model: &model,
                recording: true,
                looked,
                may_touch,
                facts: &facts,
            })
            .step
        };
        assert_eq!(with_table(&looked, true), Step::LookAtJoint { joint: 2 });
        looked.insert(motor_of(&model, 2).unwrap().0.clone());
        assert_eq!(with_table(&looked, true), Step::TouchTable);
        // Once tried, or when the program does not know the free space, a person is asked.
        assert_eq!(with_table(&looked, false), Step::TouchMark { joint: 2 });
        let mark = facts.touch(None, 2, vec![0.0], 1.0).unwrap();
        facts.touch(Some(mark), 2, vec![1.0], 1.0).unwrap();
        let mut lengths = 0;
        while let Step::MeasureLength { joints } = advice(&model, &looked, &facts) {
            assert!(joints.contains(&2));
            facts.set_length(joints, 100.0, 1.0);
            lengths += 1;
        }
        assert!(lengths > 0);
        assert!(matches!(
            advice(&model, &looked, &facts),
            Step::StateRelation { .. }
        ));
    }

    #[test]
    fn touches_are_not_advised_when_they_cannot_help() {
        let looked: BTreeSet<String> = (1..=9).map(|motor| motor.to_string()).collect();
        let facts = Facts::default();
        let step = |model: &Mechanism| {
            advise(&State {
                model,
                recording: true,
                looked: &looked,
                may_touch: true,
                facts: &facts,
            })
            .step
        };
        // A machine whose axes are too uncertain must not come near a table.
        let mut unsure = model(&[2]);
        for joint in &mut unsure.joints {
            joint.axis.deviation = Some(0.5);
        }
        assert_ne!(step(&unsure), Step::TouchTable);
        assert_eq!(step(&model(&[2])), Step::TouchTable);
    }

    #[test]
    fn only_the_joints_that_carry_the_tip_learn_from_a_contact() {
        let mut model = model(&[]);
        let all = touchable(&model, &(0..model.joints.len()).collect::<Vec<_>>());
        assert_eq!(all, [0, 1, 2, 3, 4, 5]);
        // A short part on the side of the second joint, which does not carry the tip.
        let mut link = model.links[0].clone();
        link.shape.clear();
        model.links.push(link);
        let mut side = model.joints[1].clone();
        side.parent = model.joints[1].child;
        side.child = mechanism::LinkId(model.links.len() - 1);
        model.joints.push(side);
        assert_eq!(touchable(&model, &[1, 6]), [1]);
    }

    #[test]
    fn without_a_recording_no_help_is_offered() {
        let model = model(&[1]);
        let step = advise(&State {
            model: &model,
            recording: false,
            looked: &BTreeSet::new(),
            may_touch: true,
            facts: &Facts::default(),
        });
        assert_eq!(step.step, Step::Nothing);
        assert!(step.text.contains("Learn the machine again"));
    }
}
