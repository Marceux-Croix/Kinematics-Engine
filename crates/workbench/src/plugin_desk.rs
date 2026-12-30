//! The plugins that the user can choose and the ones in use. Loading takes time, so
//! it runs beside the control loop.

use plugins::{Call, Control, Kind, Manifest, SharedSlot, Shelf, Slot, sample, share};
use protocol::{ControlInfo, ControlShape, PluginInfo, PluginKind};
use session_log::SessionReader;
use std::{
    collections::HashMap,
    fs,
    path::{Path, PathBuf},
    sync::{
        Arc, Mutex, MutexGuard,
        atomic::{AtomicBool, Ordering},
    },
    thread,
};

/// The plugins folder and the plugins in use, shared between threads.
#[derive(Clone)]
pub struct PluginDesk {
    shelf: Arc<Shelf>,
    sessions: PathBuf,
    /// Programs that the user allowed at the start of the workbench.
    allowed: Arc<Vec<String>>,
    in_use: Arc<Mutex<InUse>>,
    changed: Arc<AtomicBool>,
}

/// What changes while the program runs.
#[derive(Default)]
struct InUse {
    slots: HashMap<PluginKind, SharedSlot>,
    problems: HashMap<String, String>,
    loading: bool,
}

/// Recorded calls that a new version must answer.
const REHEARSAL: usize = 8;
/// Newest sessions that are searched for recorded calls.
const SESSIONS_TO_SEARCH: usize = 5;

impl PluginDesk {
    /// `folder` holds the plugins, `sessions` the records, and `allowed` names the approved
    /// programs.
    pub fn new(folder: &Path, sessions: PathBuf, allowed: Vec<String>) -> Self {
        Self {
            shelf: Arc::new(Shelf::new(folder)),
            sessions,
            allowed: Arc::new(allowed),
            in_use: Arc::default(),
            changed: Arc::default(),
        }
    }

    /// The state behind its lock.
    fn lock(&self) -> MutexGuard<'_, InUse> {
        self.in_use.lock().expect("no panic while locked")
    }

    /// Whether `list` has something new to say.
    pub fn take_changed(&self) -> bool {
        self.changed.swap(false, Ordering::SeqCst)
    }

    /// The plugin in use for this part.
    pub fn slot(&self, kind: PluginKind) -> Option<SharedSlot> {
        self.lock().slots.get(&kind).cloned()
    }

    /// All plugins of the folder, for the window.
    pub fn list(&self) -> Vec<PluginInfo> {
        let in_use = self.lock();
        let shelf = self.shelf.list().into_iter();
        shelf
            .filter_map(|listed| match listed.manifest {
                // A driver is chosen at the start, with the motors.
                Ok(manifest) => shown(manifest.kind).map(|kind| describe(&manifest, kind, &in_use)),
                Err(error) => Some(PluginInfo {
                    name: listed
                        .folder
                        .file_name()
                        .map_or(String::new(), |name| name.to_string_lossy().into_owned()),
                    version: String::new(),
                    kind: None,
                    active: false,
                    controls: vec![],
                    problem: Some(error.to_string()),
                }),
            })
            .collect()
    }

    /// Stops using the plugin of this part.
    pub fn put_away(&self, kind: PluginKind) {
        self.lock().slots.remove(&kind);
        self.changed.store(true, Ordering::SeqCst);
    }

    /// Loads a plugin beside the control loop. The result shows in `list`.
    pub fn take(&self, kind: PluginKind, name: &str) -> Result<(), String> {
        let (folder, manifest) = self.shelf.find(name).ok_or("There is no such plugin.")?;
        if shown(manifest.kind) != Some(kind) {
            return Err("This plugin does something else.".into());
        }
        self.work(manifest.name.clone(), move |desk| {
            let sample = desk.rehearsal(&manifest);
            let allow = desk.allowed.contains(&manifest.name);
            let slot = Slot::load(&folder, allow, &sample).map_err(|fault| fault.to_string())?;
            desk.lock().slots.insert(kind, share(slot));
            Ok(())
        })
    }

    /// Swaps the plugin in use for the version that lies in its folder now.
    pub fn swap(&self, kind: PluginKind) -> Result<(), String> {
        let slot = self.slot(kind).ok_or("No plugin is in use there.")?;
        let name = {
            let slot = slot.lock().expect("no plugin call panics");
            slot.manifest().name.clone()
        };
        let (folder, manifest) = self.shelf.find(&name).ok_or("There is no such plugin.")?;
        self.work(name, move |desk| {
            let sample = desk.rehearsal(&manifest);
            let mut slot = slot.lock().expect("no plugin call panics");
            slot.swap(&folder, &sample)
                .map_err(|error| error.to_string())
        })
    }

    /// Sets a control of the plugin in use. Fails when the plugin is busy.
    pub fn set(&self, kind: PluginKind, control: &str, value: f64) -> Result<(), String> {
        let slot = self.slot(kind).ok_or("No plugin is in use there.")?;
        // The control loop must not wait for a plugin that is at work.
        let mut slot = slot
            .try_lock()
            .map_err(|_| "The plugin is busy. Try again.")?;
        if !slot.set(control, value) {
            return Err("The plugin has no such control.".into());
        }
        self.changed.store(true, Ordering::SeqCst);
        Ok(())
    }

    /// Runs a loading job on a thread, one at a time, and keeps its error for `list`.
    fn work(
        &self,
        name: String,
        job: impl FnOnce(&Self) -> Result<(), String> + Send + 'static,
    ) -> Result<(), String> {
        let mut in_use = self.lock();
        if std::mem::replace(&mut in_use.loading, true) {
            return Err("Another plugin is loading.".into());
        }
        in_use.problems.remove(&name);
        drop(in_use);
        let desk = self.clone();
        thread::spawn(move || {
            let result = job(&desk);
            let mut in_use = desk.lock();
            in_use.loading = false;
            if let Err(problem) = result {
                in_use.problems.insert(name, problem);
            }
            desk.changed.store(true, Ordering::SeqCst);
        });
        Ok(())
    }

    /// Calls from the newest recorded session that has some for this plugin.
    fn rehearsal(&self, manifest: &Manifest) -> Vec<Call> {
        let entries = fs::read_dir(&self.sessions).into_iter().flatten().flatten();
        let mut folders: Vec<PathBuf> = entries.map(|entry| entry.path()).collect();
        // Sessions are named after the second in which they started.
        folders.sort();
        let newest = folders.iter().rev().take(SESSIONS_TO_SEARCH);
        newest
            .filter_map(|folder| {
                let session = SessionReader::open(folder).ok()?;
                sample(&session, manifest.kind, &manifest.defaults()).ok()
            })
            .find(|calls| !calls.is_empty())
            .map(|mut calls| {
                calls.truncate(REHEARSAL);
                calls
            })
            .unwrap_or_default()
    }
}

/// `None` for a type that the window does not choose.
fn shown(kind: Kind) -> Option<PluginKind> {
    match kind {
        Kind::Exporter => Some(PluginKind::Exporter),
        Kind::Explorer => Some(PluginKind::Explorer),
        Kind::Tracker => Some(PluginKind::Tracker),
        Kind::Driver => None,
    }
}

/// What the window shows of one plugin.
fn describe(manifest: &Manifest, kind: PluginKind, in_use: &InUse) -> PluginInfo {
    let slot = in_use
        .slots
        .get(&kind)
        .and_then(|slot| slot.try_lock().ok());
    let slot = slot.filter(|slot| slot.manifest().name == manifest.name);
    let running = slot.as_ref().map_or(manifest, |slot| slot.manifest());
    let settings = slot.as_ref().map(|slot| slot.settings().to_vec());
    let settings = settings.unwrap_or_else(|| manifest.defaults());
    let controls = running.controls.iter().map(|(name, control)| {
        let (shape, label) = match control {
            Control::Slider {
                min, max, label, ..
            } => (
                ControlShape::Slider {
                    min: *min,
                    max: *max,
                },
                label,
            ),
            Control::Switch { label, .. } => (ControlShape::Switch, label),
        };
        let setting = settings.iter().find(|setting| setting.name == *name);
        ControlInfo {
            name: name.clone(),
            label: label.clone().unwrap_or_else(|| name.clone()),
            shape,
            value: setting.map_or(0.0, |setting| setting.value),
        }
    });
    let returned = slot.as_ref().and_then(|slot| slot.returned.clone());
    let returned =
        returned.map(|why| format!("The new version failed, so the old one runs: {why}"));
    PluginInfo {
        name: manifest.name.clone(),
        version: running.version.clone(),
        kind: Some(kind),
        active: slot.is_some(),
        controls: controls.collect(),
        problem: in_use.problems.get(&manifest.name).cloned().or(returned),
    }
}
