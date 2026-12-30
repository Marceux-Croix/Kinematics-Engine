//! Holds the draft that the window shows. It is kept apart from the knowledge of the arm, so
//! that nothing can plan, move or save with it.

use mechanism::Mechanism;
use std::time::{Duration, Instant};

/// The window gets at most one draft in this time.
const APART: Duration = Duration::from_secs(2);

/// The newest draft of the model and the one that the window shows.
#[derive(Default)]
pub struct Drafts {
    /// The newest draft that is not shown yet. An older one that still waited is dropped.
    waiting: Option<Mechanism>,
    shown: Option<Mechanism>,
    shown_at: Option<Instant>,
    changed: bool,
}

impl Drafts {
    /// Takes a new draft. It is shown by a later `publish`.
    pub fn offer(&mut self, model: Mechanism) {
        self.waiting = Some(model);
    }

    /// Shows the waiting draft, once enough time has passed since the last one.
    pub fn publish(&mut self, now: Instant) {
        let is_early = self.shown_at.is_some_and(|at| now - at < APART);
        if !is_early && let Some(model) = self.waiting.take() {
            self.shown = Some(model);
            self.shown_at = Some(now);
            self.changed = true;
        }
    }

    /// Removes every draft.
    pub fn clear(&mut self) {
        self.changed |= self.shown.is_some();
        self.waiting = None;
        self.shown = None;
        self.shown_at = None;
    }

    /// The draft that the window shows now.
    pub fn shown(&self) -> Option<&Mechanism> {
        self.shown.as_ref()
    }

    /// The message for the window, when it has something new to hear.
    pub fn take_changed(&mut self) -> Option<protocol::Draft> {
        std::mem::take(&mut self.changed).then(|| protocol::Draft {
            model: self.shown.clone().map(Box::new),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn draft(links: usize) -> Mechanism {
        let link = mechanism::Link {
            name: "part".into(),
            points: vec![],
            shape: vec![],
            body: None,
            weight: None,
        };
        Mechanism {
            links: vec![link; links],
            ..Mechanism::default()
        }
    }

    fn links(message: Option<protocol::Draft>) -> Option<usize> {
        message.map(|draft| draft.model.map_or(0, |model| model.links.len()))
    }

    #[test]
    fn at_most_one_draft_in_two_seconds_and_the_newest_wins() {
        let start = Instant::now();
        let mut drafts = Drafts::default();
        drafts.offer(draft(1));
        drafts.publish(start);
        assert_eq!(links(drafts.take_changed()), Some(1));
        drafts.offer(draft(2));
        drafts.publish(start + APART / 4);
        drafts.offer(draft(3));
        drafts.publish(start + APART / 2);
        assert_eq!(links(drafts.take_changed()), None);
        drafts.publish(start + APART);
        assert_eq!(links(drafts.take_changed()), Some(3));
    }

    #[test]
    fn a_cleared_draft_is_gone_and_the_window_hears_it_once() {
        let start = Instant::now();
        let mut drafts = Drafts::default();
        drafts.clear();
        assert_eq!(links(drafts.take_changed()), None);
        drafts.offer(draft(1));
        drafts.publish(start);
        drafts.take_changed();
        drafts.offer(draft(2));
        drafts.clear();
        assert_eq!(links(drafts.take_changed()), Some(0));
        drafts.publish(start + APART);
        assert!(drafts.shown().is_none());
        assert_eq!(links(drafts.take_changed()), None);
    }
}
