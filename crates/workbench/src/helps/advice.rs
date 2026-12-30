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
    pub facts: &'a Facts,
}

fn say(step: Step, text: String) -> Advice {
    Advice { step, text }
}

/// First a second look, then what a person can give. Touches that the program makes itself
/// are not offered yet; their place is between the two.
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
    if let Some(&joints) = pairs.iter().find(|&&pair| !measured(pair, false)) {
        let [a, b] = joints.map(name);
        let words = format!("If you know how the axes of {a} and {b} lie to each other, say it.");
        return say(Step::StateRelation { joints }, words);
    }
    say(Step::Nothing, "No further help is known.".into())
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
    fn a_second_look_comes_first_then_length_mark_and_relation() {
        let model = model(&[2]);
        let (mut looked, mut facts) = (BTreeSet::new(), Facts::default());
        assert_eq!(
            advice(&model, &looked, &facts),
            Step::LookAtJoint { joint: 2 }
        );
        looked.insert(motor_of(&model, 2).unwrap().0.clone());
        let mut lengths = 0;
        while let Step::MeasureLength { joints } = advice(&model, &looked, &facts) {
            assert!(joints.contains(&2));
            facts.set_length(joints, 100.0, 1.0);
            lengths += 1;
        }
        assert!(lengths > 0);
        assert_eq!(
            advice(&model, &looked, &facts),
            Step::TouchMark { joint: 2 }
        );
        let mark = facts.touch(None, 2, vec![0.0], 1.0).unwrap();
        facts.touch(Some(mark), 2, vec![1.0], 1.0).unwrap();
        assert!(matches!(
            advice(&model, &looked, &facts),
            Step::StateRelation { .. }
        ));
    }

    #[test]
    fn without_a_recording_no_help_is_offered() {
        let model = model(&[1]);
        let step = advise(&State {
            model: &model,
            recording: false,
            looked: &BTreeSet::new(),
            facts: &Facts::default(),
        });
        assert_eq!(step.step, Step::Nothing);
        assert!(step.text.contains("Learn the machine again"));
    }
}
