//! Calculates the machine again from the recording and the facts. It only computes, so it
//! runs beside the control loop.

use super::{
    carry::Placement,
    facts::Facts,
    numbers::{evidence, in_order, millimeters_per_unit, number_in},
    recording::Recording,
};
use crate::uncounted;
use estimator::{Fit, Verdict, find_structure, fit, refine_with, to_mechanism};
use mechanism::{Learned, Mechanism, MotorAddress};
use std::sync::Arc;

/// What one calculation needs.
pub struct Job {
    pub recording: Arc<Recording>,
    /// The answer from the pictures of `recording` alone. `None` calculates it.
    pub base: Option<Arc<Fit>>,
    pub facts: Facts,
    /// The model whose joint numbers the facts use.
    pub before: Mechanism,
}

/// The answer of one calculation.
pub struct Solved {
    pub recording: Arc<Recording>,
    pub base: Arc<Fit>,
    /// The new model. It has one camera for each view of the recording.
    pub model: Mechanism,
    pub placement: Placement,
    /// The facts with the joint numbers of `model`.
    pub facts: Facts,
    /// Facts that went, because the new model does not have their joints.
    pub lost: usize,
    pub verdicts: Vec<(u32, Verdict)>,
}

pub fn solve(job: Job) -> Result<Solved, String> {
    let Job {
        recording,
        base,
        mut facts,
        before,
    } = job;
    let names = recording.motors.iter().cloned().map(MotorAddress);
    let names: Vec<_> = names.collect();
    let seen = &recording.seen;
    let base = match base {
        Some(base) => base,
        None => {
            let structure = find_structure(seen, recording.noise);
            let answer = fit(seen, &structure, recording.noise);
            Arc::new(answer.map_err(|error| error.to_string())?)
        }
    };
    let plain = to_mechanism(&base, seen, &names);
    let millimeters = millimeters_per_unit(&before, &facts);
    let lost = facts.renumber(|joint| number_in(&before, &plain, joint));
    let (given, order) = evidence(&facts, millimeters);
    let (answer, scale, verdicts) = if order.is_empty() {
        ((*base).clone(), None, vec![])
    } else {
        let assisted = refine_with(&base, seen, recording.noise, &given);
        let verdicts = in_order(assisted.verdicts, &order);
        (assisted.fit, assisted.scale, verdicts)
    };
    let mut model = to_mechanism(&answer, seen, &names);
    uncounted::mark(&mut model, &recording.unsure);
    model.millimeters_per_unit =
        scale.map(|scale| Learned::estimated(scale.millimeters_per_unit, scale.deviation));
    if recording.albums.are_whole() {
        recording.albums.give_shapes(&mut model);
    }
    let placement = Placement::of(&answer, &model).ok_or("the answer has no camera")?;
    Ok(Solved {
        recording,
        base,
        model,
        placement,
        facts,
        lost,
        verdicts,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::helps::{facts::Fact, test_data};
    use protocol::Relation;

    #[test]
    fn a_length_gives_the_model_its_size_and_removing_it_takes_it_away() {
        let (seen, design) = test_data::desktop();
        let recording = Arc::new(Recording {
            seen,
            motors: (0..design.start.len()).map(|m| m.to_string()).collect(),
            noise: 0.4,
            views: vec![0],
            unsure: vec![],
            albums: Default::default(),
        });
        let job = |base, facts, before| {
            solve(Job {
                recording: recording.clone(),
                base,
                facts,
                before,
            })
            .unwrap()
        };
        let first = job(None, Facts::default(), design.mechanism.clone());
        assert!(first.model.millimeters_per_unit.is_none());
        let measurable = first.model.measurable_distances();
        let (pair, distance) = measurable[0];
        let joints = [pair[0].0, pair[1].0];
        let mut facts = Facts::default();
        let id = facts.set_length(joints, 200.0, 1.0);
        facts.add(Fact::Relation {
            joints: [0, 99],
            relation: Relation::Parallel,
            tolerance: None,
        });
        let sized = job(Some(first.base.clone()), facts, first.model.clone());
        let scale = sized.model.millimeters_per_unit.clone().unwrap().value;
        assert!((scale * distance / 200.0 - 1.0).abs() < 0.05, "{scale}");
        assert!(matches!(
            sized.verdicts.iter().find(|(other, _)| *other == id),
            Some((_, Verdict::Fits { .. }))
        ));
        // The relation names a joint that does not exist, so it goes away.
        assert_eq!((sized.lost, sized.verdicts.len()), (1, 1));
        let back = job(Some(first.base), Facts::default(), sized.model);
        assert!(back.model.millimeters_per_unit.is_none());
    }
}
