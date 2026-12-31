//! Keeps the learned model and what the helps need in one file, so that a restart has them.

use super::{carry::Placement, facts::Facts, recording::Recording};
use learner::StartLook;
use mechanism::{Mechanism, from_json, to_json};
use serde::{Deserialize, Serialize};
use std::{
    collections::BTreeSet,
    fs,
    io::ErrorKind,
    path::{Path, PathBuf},
    sync::{Arc, mpsc},
    thread,
};

/// All that is kept.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Kept {
    /// The model in its own file format, which has a version.
    model: String,
    pub boxes: Vec<[[f64; 3]; 2]>,
    pub floor: Option<f64>,
    /// Motor positions of the first pictures.
    pub reference: Vec<f64>,
    /// A model without a recording loads too; the helps are then not available.
    #[serde(default)]
    pub recording: Option<Arc<Recording>>,
    #[serde(default)]
    pub placement: Option<Placement>,
    #[serde(default)]
    pub facts: Facts,
    /// The motors whose joints were looked at again.
    #[serde(default)]
    pub looked: BTreeSet<String>,
    /// Whether the table was already tried.
    #[serde(default)]
    pub touched: bool,
    /// What the start position looks like, for a machine whose motors only count their steps. An
    /// older file has none.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start_look: Option<Arc<StartLook>>,
}

impl Kept {
    pub fn new(model: &Mechanism) -> Result<Self, String> {
        Ok(Self {
            model: to_json(model).map_err(|error| error.to_string())?,
            boxes: vec![],
            floor: None,
            reference: vec![],
            recording: None,
            placement: None,
            facts: Facts::default(),
            looked: BTreeSet::new(),
            touched: false,
            start_look: None,
        })
    }

    pub fn model(&self) -> Result<Mechanism, String> {
        from_json(&self.model).map_err(|error| error.to_string())
    }
}

/// Reads the file. `None` when there is none yet.
pub fn load(path: &Path) -> Result<Option<Kept>, String> {
    let text = match fs::read_to_string(path) {
        Ok(text) => text,
        Err(error) if error.kind() == ErrorKind::NotFound => return Ok(None),
        Err(error) => return Err(error.to_string()),
    };
    serde_json::from_str(&text)
        .map(Some)
        .map_err(|error| error.to_string())
}

/// A crash while writing must not destroy the earlier file.
fn write(path: &Path, kept: &Kept) -> std::io::Result<()> {
    if let Some(folder) = path.parent() {
        fs::create_dir_all(folder)?;
    }
    let draft = path.with_extension("draft");
    fs::write(&draft, serde_json::to_vec(kept)?)?;
    fs::rename(draft, path)
}

/// Writes on its own thread, because the control loop must not wait for the disk.
pub struct Keeper {
    tell: mpsc::Sender<Kept>,
    #[cfg_attr(not(test), allow(dead_code))] // only the tests wait for the writer
    writer: thread::JoinHandle<()>,
}

impl Keeper {
    pub fn start(path: PathBuf) -> Self {
        let (tell, told) = mpsc::channel::<Kept>();
        let writer = thread::spawn(move || {
            while let Ok(mut kept) = told.recv() {
                // Only the newest state counts.
                kept = told.try_iter().last().unwrap_or(kept);
                if let Err(error) = write(&path, &kept) {
                    eprintln!("The learned model was not saved: {error}");
                }
            }
        });
        Self { tell, writer }
    }

    pub fn keep(&self, kept: Kept) {
        let _ = self.tell.send(kept);
    }

    /// Waits until all that was given is written.
    #[cfg(test)]
    pub fn finish(self) {
        drop(self.tell);
        self.writer.join().expect("the writer does not panic");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn path(name: &str) -> PathBuf {
        let folder = std::env::temp_dir().join(format!("kept-{name}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&folder);
        folder.join("machine.json")
    }

    #[test]
    fn what_is_kept_comes_back() {
        let path = path("round");
        assert!(load(&path).unwrap().is_none());
        let model = sim::design_by_name("desktop").unwrap().mechanism;
        let mut kept = Kept::new(&model).unwrap();
        kept.facts.set_length([0, 1], 100.0, 1.0);
        kept.facts.set_table(super::super::facts::Fact::Table {
            joint: 2,
            contacts: vec![vec![0.5, 1.0]; 7],
            error: 0.01,
        });
        kept.touched = true;
        kept.reference = vec![0.5];
        let (seen, _) = crate::helps::test_data::seen(3, 2);
        kept.recording = Some(Arc::new(Recording {
            seen,
            motors: vec!["1".into(), "2".into()],
            noise: 0.4,
            views: vec![0],
            unsure: vec![],
            albums: Default::default(),
        }));
        let keeper = Keeper::start(path.clone());
        keeper.keep(kept.clone());
        keeper.finish();
        let back = load(&path).unwrap().unwrap();
        assert_eq!(back.model().unwrap().joints.len(), model.joints.len());
        assert_eq!(back.facts, kept.facts);
        assert!(back.touched);
        let (a, b) = (back.recording.unwrap(), kept.recording.unwrap());
        assert_eq!(a.motors, b.motors);
        assert_eq!(a.seen.motors.len(), b.seen.motors.len());
        fs::remove_dir_all(path.parent().unwrap()).unwrap();
    }

    #[test]
    fn a_file_without_a_recording_still_loads() {
        let model = sim::design_by_name("desktop").unwrap().mechanism;
        let text = serde_json::json!({
            "model": to_json(&model).unwrap(),
            "boxes": [], "floor": null, "reference": []
        });
        let kept: Kept = serde_json::from_value(text).unwrap();
        assert!(kept.recording.is_none() && kept.facts.is_empty());
        assert!(kept.start_look.is_none());
        // The file of a machine without counting motors stays as it was.
        let text = serde_json::to_string(&kept).unwrap();
        assert!(!text.contains("start_look"));
        assert!(kept.model().is_ok());
    }
}
