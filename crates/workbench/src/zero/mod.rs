//! Whether the counts of motors without a sensor can be trusted, and what the user is told when
//! not.
//!
//! The count of such a motor begins at zero when it gets power, and it does not notice lost
//! steps. So a saved model fits only after the pictures, or a person, have shown where the machine
//! stands. A machine whose motors all measure their positions never uses any of this.
//!
//! ```text
//! Unknown --the pictures show the start position, or a person says so--> Sure
//! Unknown --the pictures show it a little beside--> Doubtful
//! Doubtful --the machine went to the start position, and the pictures agree--> Sure
//! Sure --lost steps are seen, or a learning run ends early--> Doubtful
//! any --the motors lost their power, or a correction does not help--> Unknown
//! ```

mod interval;
pub mod look;
mod power;
pub mod words;

pub use interval::Interval;
pub use power::PowerWatch;

use learner::{Finding, StartLook};
use protocol::StartCheck;
use std::sync::{Arc, mpsc};

/// How far the counts can be trusted.
#[derive(Clone, Debug, Default, PartialEq)]
pub enum Trust {
    /// Nothing speaks against them.
    #[default]
    Sure,
    /// They are nearly right. Only the slow move to the start position is allowed. The words say
    /// why.
    Doubtful(String),
    /// They can be anything. Nothing may move. The words say why.
    Unknown(String),
}

/// A look at the machine where it stands. Nothing moves for it.
pub struct Looking {
    pub answer: mpsc::Receiver<Finding>,
    /// A person says that the machine stands in its start position.
    pub is_confirmed: bool,
}

/// What the program knows about the counts.
pub struct Zero {
    /// Whether any motor only counts its steps.
    counts: bool,
    pub trust: Trust,
    /// What the start position looks like. `None` for a model that was saved without it.
    pub start: Option<Arc<StartLook>>,
    pub looking: Option<Looking>,
    pub power: PowerWatch,
    pub interval: Interval,
    /// The user was told that no camera can show lost steps.
    pub has_told: bool,
}

impl Zero {
    /// For a machine with such motors, or without.
    pub fn new(counts: bool) -> Self {
        Self {
            counts,
            trust: Trust::Sure,
            start: None,
            looking: None,
            power: PowerWatch::default(),
            interval: Interval::default(),
            has_told: false,
        }
    }

    /// Whether any motor only counts its steps. Without one, nothing here is used.
    pub fn counts(&self) -> bool {
        self.counts
    }

    /// Why the machine must not be driven with the model, or nothing.
    pub fn may_drive(&self) -> Result<(), String> {
        match &self.trust {
            Trust::Sure => Ok(()),
            Trust::Doubtful(why) | Trust::Unknown(why) => Err(why.clone()),
        }
    }

    /// The machine was just learned, so its counts and its model agree.
    pub fn learned(&mut self, start: Option<StartLook>) {
        self.trust = Trust::Sure;
        self.start = start.map(Arc::new);
        self.looking = None;
        self.interval = Interval::default();
        self.has_told = false;
    }

    /// A saved model was loaded.
    pub fn restored(&mut self, start: Option<Arc<StartLook>>) {
        if !self.counts {
            return;
        }
        let why = match &start {
            Some(_) => words::AFTER_START,
            None => words::NO_PICTURES,
        };
        self.start = start;
        self.trust = Trust::Unknown(why.into());
    }

    /// A learning run begins. If it ends early, steps that it saw lost are not in the counts.
    pub fn learning_begins(&mut self) {
        self.looking = None;
        if self.counts && self.trust == Trust::Sure {
            self.trust = Trust::Doubtful(words::LEARNING_ENDED.into());
        }
    }

    /// Leaves out a camera that has a new place now. Returns whether another one still sees the
    /// start position as before.
    pub fn forget_camera(&mut self, camera: usize) -> bool {
        if let Some(start) = &mut self.start {
            Arc::make_mut(start).forget_camera(camera);
        }
        self.can_look()
    }

    /// Whether the pictures can show the start position.
    pub fn can_look(&self) -> bool {
        self.start.as_ref().is_some_and(|start| start.is_useful())
    }

    /// What the window shows while the counts are not sure.
    pub fn report(&self) -> Option<StartCheck> {
        let (why, moves) = match &self.trust {
            Trust::Sure => return None,
            Trust::Doubtful(why) => (why, true),
            Trust::Unknown(why) => (why, false),
        };
        Some(StartCheck {
            why: why.clone(),
            can_look: self.can_look(),
            moves,
            looks: self.looking.is_some(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_saved_model_is_not_trusted_only_where_a_motor_counts() {
        let mut measured = Zero::new(false);
        measured.restored(None);
        measured.learning_begins();
        assert!(measured.may_drive().is_ok() && measured.report().is_none());

        let mut counted = Zero::new(true);
        assert!(counted.may_drive().is_ok());
        counted.restored(None);
        assert_eq!(counted.may_drive(), Err(words::NO_PICTURES.into()));
        let report = counted.report().unwrap();
        assert!(!report.can_look && !report.moves && !report.looks);
    }

    #[test]
    fn a_learning_run_that_ends_early_leaves_a_doubt_and_a_whole_one_does_not() {
        let mut zero = Zero::new(true);
        zero.learning_begins();
        assert!(zero.may_drive().is_err() && zero.report().unwrap().moves);
        zero.learned(None);
        assert_eq!(zero.trust, Trust::Sure);
        // What was unknown before the run is still unknown after it.
        zero.restored(None);
        zero.learning_begins();
        assert!(matches!(zero.trust, Trust::Unknown(_)));
    }
}
