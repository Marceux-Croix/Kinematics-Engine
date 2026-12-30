//! Chooses what follows the points on the machine: a plugin, else the neural tracker, else
//! the classical one when the files of the neural tracker are missing.

use neural::{Model, NeuralTracker, TrackerFiles};
use plugins::{PluginTracker, SharedSlot};
use std::{
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
};
use vision::{ClassicTracker, Tracker};

/// Where the files of the neural tracker are, and the model once it is loaded.
#[derive(Clone)]
pub struct Following {
    folder: PathBuf,
    model: Arc<Mutex<Option<Arc<Model>>>>,
}

impl Following {
    /// `folder` holds the files of the neural tracker.
    pub fn new(folder: PathBuf) -> Self {
        Self {
            folder,
            model: Arc::default(),
        }
    }

    /// The tracker for one learning run.
    pub fn choose(&self, plugin: Option<SharedSlot>) -> Chosen {
        let fault = Arc::default();
        if let Some(slot) = plugin {
            return Chosen {
                kind: Kind::Plugin(slot),
                fault,
                remark: None,
            };
        }
        match self.model() {
            Ok(model) => Chosen {
                kind: Kind::Neural(model),
                fault,
                remark: None,
            },
            Err(reason) => Chosen {
                kind: Kind::Classic,
                fault,
                remark: Some(format!(
                    "The simple tracker is used, which finds fewer points: {reason}."
                )),
            },
        }
    }

    /// The neural tracker, when its files are there.
    pub fn network(&self) -> Option<Arc<Model>> {
        self.model().ok()
    }

    /// Loads the neural tracker once and returns it.
    fn model(&self) -> Result<Arc<Model>, String> {
        let mut loaded = self.model.lock().expect("no panic while locked");
        if let Some(model) = &*loaded {
            return Ok(model.clone());
        }
        let model = Arc::new(load(&self.folder)?);
        Ok(loaded.insert(model).clone())
    }
}

/// Loads the model files from `folder`. The error is words for the user.
fn load(folder: &Path) -> Result<Model, String> {
    let files = TrackerFiles::in_folder(folder).ok_or_else(|| {
        let folder = folder.display();
        format!("the files of the neural tracker are not in {folder}")
    })?;
    Model::load(&files).map_err(|error| error.to_string())
}

/// The tracker chosen for one learning run.
pub struct Chosen {
    kind: Kind,
    fault: Arc<Mutex<Option<String>>>,
    /// What the user should know about the choice.
    pub remark: Option<String>,
}

/// Which tracker it is.
enum Kind {
    Plugin(SharedSlot),
    Neural(Arc<Model>),
    Classic,
}

impl Chosen {
    /// A tracker for one camera.
    pub fn make(&self) -> Box<dyn Tracker + Send> {
        match &self.kind {
            Kind::Plugin(slot) => Box::new(PluginTracker::new(slot.clone(), self.fault.clone())),
            Kind::Neural(model) => Box::new(NeuralTracker::new(model.clone(), self.fault.clone())),
            Kind::Classic => Box::<ClassicTracker>::default(),
        }
    }

    /// Why the tracker stopped working during the run.
    pub fn failure(&self) -> Option<String> {
        let fault = self.fault.lock().expect("no panic while locked").take()?;
        Some(match self.kind {
            Kind::Plugin(_) => {
                format!("the tracker plugin failed: {fault}; learn again without it")
            }
            _ => format!("the tracker failed: {fault}"),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn without_its_files_the_classical_tracker_works_and_the_user_hears_it() {
        let chosen = Following::new("no/such/folder".into()).choose(None);
        assert!(matches!(chosen.kind, Kind::Classic));
        assert!(chosen.remark.unwrap().contains("no/such/folder"));
    }
}
