//! The state of the optional helps for joints that stay unknown or not exact enough.

pub mod advice;
pub mod carry;
pub mod carry_shapes;
pub mod contacts;
pub mod facts;
pub mod look;
pub mod numbers;
pub mod recording;
pub mod solve;
pub mod store;
pub mod table;
#[cfg(test)]
pub mod test_data;
mod words;

use advice::{State, advise};
use carry::Placement;
use estimator::{Fit, Verdict};
use facts::Facts;
use mechanism::Mechanism;
use protocol::{Advice, FactReport, FactStatus};
use recording::Recording;
use solve::Solved;
use std::{
    collections::{BTreeMap, BTreeSet},
    sync::{Arc, mpsc},
};
use vision::Steady;

/// The data of a second look that is not yet part of the model.
pub struct Candidate {
    pub recording: Arc<Recording>,
    /// The first picture of each camera in the look.
    pub steady: Vec<Steady>,
    /// The motor whose joint was looked at.
    pub motor: String,
}

#[derive(Default)]
pub struct Helps {
    pub recording: Option<Arc<Recording>>,
    /// The answer from the pictures alone. It is not kept, because it can be calculated again.
    pub base: Option<Arc<Fit>>,
    /// Where the answer behind the present model lies.
    pub placement: Option<Placement>,
    pub facts: Facts,
    pub(crate) verdicts: BTreeMap<u32, Verdict>,
    /// The motors whose joints were looked at again.
    pub looked: BTreeSet<String>,
    /// The motor to look at, while the machine goes back to the start position.
    pub returning: Option<String>,
    /// The motor to look at, while the look runs.
    pub looking: Option<String>,
    pub candidate: Option<Candidate>,
    /// The touches of the table run.
    pub touching: bool,
    /// The table was already tried for this model, with or without a fact.
    pub touched: bool,
    /// The calculation that runs.
    pub job: Option<mpsc::Receiver<Result<Solved, String>>>,
    /// The facts or the data changed since the last calculation began.
    pub stale: bool,
    pub keeper: Option<store::Keeper>,
}

impl Helps {
    /// Starts again after a new learning run. Earlier facts belong to the earlier model.
    pub fn learned(&mut self, recording: Recording, base: Fit, model: &Mechanism) {
        *self = Self {
            placement: Placement::of(&base, model),
            recording: Some(Arc::new(recording)),
            base: Some(Arc::new(base)),
            keeper: self.keeper.take(),
            ..Self::default()
        };
    }

    /// Drops all work that is not finished.
    pub fn forget_work(&mut self) {
        self.returning = None;
        self.looking = None;
        self.candidate = None;
        self.touching = false;
        self.job = None;
        self.stale = false;
    }

    /// The facts changed, so the machine must be calculated again. A fact keeps its old
    /// verdict until then.
    pub fn changed_facts(&mut self) {
        self.stale = true;
    }

    pub fn take_verdicts(&mut self, verdicts: Vec<(u32, Verdict)>) {
        self.verdicts = verdicts.into_iter().collect();
    }

    /// The report for the window. `model` is `None` while there is no learned model.
    /// `may_touch` says that the program knows enough of the space to move near a table.
    pub fn report(&self, model: Option<&Mechanism>, may_touch: bool) -> protocol::Helps {
        let reason = match (model, &self.recording) {
            (None, _) => Some("Learn the machine first."),
            (_, None) => Some("This model has no stored recording. Learn the machine again."),
            _ => None,
        };
        let facts = self.facts.iter().map(|(id, fact)| {
            let (status, text) = match self.verdicts.get(&id) {
                Some(verdict) => words::verdict(verdict),
                None => (FactStatus::Waiting, "Not checked yet.".into()),
            };
            FactReport {
                id,
                fact: fact.shape(),
                status,
                text,
            }
        });
        let advice = model.map_or_else(Advice::default, |model| {
            advise(&State {
                model,
                recording: self.recording.is_some(),
                looked: &self.looked,
                may_touch: may_touch && !self.touched,
                facts: &self.facts,
            })
        });
        protocol::Helps {
            available: reason.is_none(),
            reason: reason.map(String::from),
            working: self.job.is_some() || self.stale,
            facts: facts.collect(),
            advice,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_model_without_a_recording_says_why_no_help_works() {
        let model = sim::design_by_name("desktop").unwrap().mechanism;
        let report = Helps::default().report(Some(&model), false);
        assert!(!report.available && report.reason.unwrap().contains("recording"));
    }

    #[test]
    fn a_new_fact_waits_for_its_verdict() {
        let mut helps = Helps::default();
        helps.facts.set_length([0, 1], 100.0, 1.0);
        helps.changed_facts();
        let report = helps.report(None, false);
        assert!(report.working);
        assert_eq!(report.facts[0].status, FactStatus::Waiting);
    }
}
