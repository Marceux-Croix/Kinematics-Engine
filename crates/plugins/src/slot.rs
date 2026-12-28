//! The place of one plugin. A new version takes over only after it has shown on
//! recorded data that it works, and the old one stays ready.

use crate::{
    interface::{Answer, Call, Setting},
    manifest::Manifest,
    runner::{Fault, Runner, load},
};
use std::path::Path;
use thiserror::Error;

pub struct Slot {
    active: Version,
    /// The version from before the last swap, for as long as the session runs.
    earlier: Option<Version>,
    settings: Vec<Setting>,
    allow_process: bool,
    /// Calls since the last start of a tracker, to bring another version to the
    /// same state.
    history: Vec<Call>,
    /// Points that the tracker follows.
    points: usize,
    /// Why the program went back to the earlier version.
    pub returned: Option<String>,
}

struct Version {
    manifest: Manifest,
    runner: Box<dyn Runner>,
}

#[derive(Debug, Error)]
#[error("the new version was not taken: {0}")]
pub struct SwapError(#[from] pub Fault);

impl Version {
    fn load(folder: &Path, allow_process: bool) -> Result<Self, Fault> {
        let manifest = Manifest::read(folder)?;
        let runner = load(folder, &manifest, allow_process)?;
        Ok(Self { manifest, runner })
    }

    fn call(&mut self, call: &Call, points: &mut usize) -> Result<Answer, Fault> {
        let answer = self.runner.call(call)?;
        call.accepts(&answer, *points).map_err(Fault::Nonsense)?;
        if let Answer::Points(places) = &answer {
            *points = places.len();
        }
        Ok(answer)
    }

    fn rehearse(&mut self, sample: &[Call]) -> Result<(), Fault> {
        let mut points = 0;
        sample
            .iter()
            .try_for_each(|call| self.call(call, &mut points).map(drop))
    }
}

impl Slot {
    /// Loads a plugin and tries it on recorded calls.
    pub fn load(folder: &Path, allow_process: bool, sample: &[Call]) -> Result<Self, Fault> {
        let mut active = Version::load(folder, allow_process)?;
        active.rehearse(sample)?;
        Ok(Self {
            settings: active.manifest.defaults(),
            active,
            earlier: None,
            allow_process,
            history: vec![],
            points: 0,
            returned: None,
        })
    }

    pub fn manifest(&self) -> &Manifest {
        &self.active.manifest
    }

    pub fn settings(&self) -> &[Setting] {
        &self.settings
    }

    /// Whether the plugin has this control.
    pub fn set(&mut self, name: &str, value: f64) -> bool {
        let control = self.active.manifest.controls.get(name);
        let value = control.and_then(|control| control.fit(value));
        let setting = self
            .settings
            .iter_mut()
            .find(|setting| setting.name == name);
        match (setting, value) {
            (Some(setting), Some(value)) => {
                setting.value = value;
                true
            }
            _ => false,
        }
    }

    /// Loads the version that lies in the folder now. It must pass the recorded
    /// calls and reach the state of the running one. Otherwise nothing changes.
    pub fn swap(&mut self, folder: &Path, sample: &[Call]) -> Result<(), SwapError> {
        let mut new = Version::load(folder, self.allow_process)?;
        if new.manifest.kind != self.active.manifest.kind {
            return Err(SwapError(Fault::Nonsense("it is of another type".into())));
        }
        new.rehearse(sample)?;
        // Another version may pick other points, which would mix up the tracks.
        let mut points = 0;
        for call in &self.history {
            new.call(call, &mut points)?;
        }
        if points != self.points {
            let words = "it follows other points; swap it between two learning runs";
            return Err(SwapError(Fault::Nonsense(words.into())));
        }
        let old = std::mem::replace(&mut self.active, new);
        self.earlier = Some(old);
        self.returned = None;
        let kept = std::mem::take(&mut self.settings);
        self.settings = self.active.manifest.defaults();
        for setting in kept {
            self.set(&setting.name, setting.value);
        }
        Ok(())
    }

    /// Asks the plugin. When a new version fails, the earlier one answers.
    pub fn call(&mut self, call: &Call) -> Result<Answer, Fault> {
        if matches!(call, Call::Start { .. }) {
            self.history.clear();
        }
        let answer = match self.active.call(call, &mut self.points) {
            Ok(answer) => answer,
            Err(fault) => self.go_back(call, fault)?,
        };
        match call {
            Call::Start { .. } => self.history = vec![call.clone()],
            // The tracker starts from the first picture again, so what came between
            // no longer matters.
            Call::Restart => self.history.truncate(1),
            Call::Next { .. } => self.history.push(call.clone()),
            _ => {}
        }
        Ok(answer)
    }

    fn go_back(&mut self, call: &Call, fault: Fault) -> Result<Answer, Fault> {
        let Some(mut earlier) = self.earlier.take() else {
            return Err(fault);
        };
        let mut points = 0;
        for past in &self.history {
            earlier.call(past, &mut points)?;
        }
        let answer = earlier.call(call, &mut points)?;
        self.points = points;
        self.active = earlier;
        self.returned = Some(fault.to_string());
        Ok(answer)
    }
}
