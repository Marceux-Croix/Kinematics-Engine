//! Makes plugins look like the built-in parts that they replace: the exporter, the explorer (which
//! chooses poses while the machine learns) and the tracker (which follows points in pictures).

use crate::{
    interface::{Answer, Call, Document, Picture, Place},
    runner::Fault,
    slot::Slot,
};
use estimator::{Fit, Observations};
use learner::Explorer;
use std::sync::{Arc, Mutex, MutexGuard};
use vision::{Gray, Seen, Tracker};

/// A slot that the learning uses while the user may swap the plugin in it.
pub type SharedSlot = Arc<Mutex<Slot>>;

/// Wraps a slot so that several parts can use it.
pub fn share(slot: Slot) -> SharedSlot {
    Arc::new(Mutex::new(slot))
}

/// Locks the slot for one use.
fn lock(slot: &SharedSlot) -> MutexGuard<'_, Slot> {
    slot.lock().expect("no plugin call panics")
}

/// Asks an exporter plugin to write a model (a mechanism file in JSON). The error is a message for
/// the user.
pub fn save_with(slot: &SharedSlot, model: String) -> Result<Document, String> {
    let mut slot = lock(slot);
    let settings = slot.settings().to_vec();
    match slot.call(&Call::Save { model, settings }) {
        Ok(Answer::Saved(result)) => result,
        Ok(_) => Err("The plugin gave no document.".into()),
        Err(fault) => Err(format!("The plugin failed: {fault}.")),
    }
}

/// An explorer plugin, with the built-in explorer in reserve. After the first failure of the
/// plugin, only the reserve is asked.
pub struct PluginExplorer<'a> {
    /// Slot of the plugin.
    pub slot: SharedSlot,
    /// The built-in explorer.
    pub reserve: &'a mut dyn Explorer,
    /// Poses that the plugin may ask for before the learning ends anyway.
    pub most: usize,
    /// Why the plugin failed, once it did.
    pub fault: Option<Fault>,
}

impl Explorer for PluginExplorer<'_> {
    fn next(&mut self, seen: &Observations, reach: f64) -> Option<Vec<f64>> {
        if self.fault.is_none() {
            self.most = self.most.checked_sub(1)?;
            let mut slot = lock(&self.slot);
            let settings = slot.settings().to_vec();
            let poses = seen.motors.clone();
            let call = Call::NextPose {
                poses,
                reach,
                settings,
            };
            match slot.call(&call) {
                Ok(Answer::Pose(pose)) => return pose,
                Ok(_) => self.fault = Some(Fault::Nonsense("it gave no pose".into())),
                Err(fault) => self.fault = Some(fault),
            }
        }
        self.reserve.next(seen, reach)
    }

    /// A plugin that works chooses every pose itself.
    fn farther(&mut self, seen: &Observations, widest: f64) -> Option<Vec<f64>> {
        self.fault.as_ref()?;
        self.reserve.farther(seen, widest)
    }

    fn planned(&mut self) -> Option<Vec<f64>> {
        self.fault.as_ref()?;
        self.reserve.planned()
    }

    /// Only the built-in explorer in reserve has answers.
    fn answer(&mut self) -> Option<Fit> {
        self.reserve.answer()
    }
}

/// A tracker plugin. After a failure it sees no point any more, and the caller finds the reason in
/// `fault`.
pub struct PluginTracker {
    slot: SharedSlot,
    points: usize,
    fault: Arc<Mutex<Option<String>>>,
}

impl PluginTracker {
    /// Uses the plugin in `slot` and writes its first failure into `fault`.
    pub fn new(slot: SharedSlot, fault: Arc<Mutex<Option<String>>>) -> Self {
        Self {
            slot,
            points: 0,
            fault,
        }
    }

    /// Asks the plugin. Returns `None` after a failure, now or earlier.
    fn call(&self, call: &Call) -> Option<Answer> {
        let mut fault = self.fault.lock().expect("no panic while locked");
        if fault.is_some() {
            return None;
        }
        match lock(&self.slot).call(call) {
            Ok(answer) => Some(answer),
            Err(error) => {
                *fault = Some(error.to_string());
                None
            }
        }
    }
}

impl Tracker for PluginTracker {
    fn start(&mut self, first: Gray, moving: &[Gray]) -> Vec<[f64; 2]> {
        let settings = lock(&self.slot).settings().to_vec();
        let answer = self.call(&Call::Start {
            first: Picture::from(&first),
            moving: moving.iter().map(Picture::from).collect(),
            settings,
        });
        let Some(Answer::Points(places)) = answer else {
            return vec![];
        };
        self.points = places.len();
        places.iter().map(|place| [place.x, place.y]).collect()
    }

    fn next(&mut self, picture: Gray) -> Vec<Option<Seen>> {
        let now = Picture::from(&picture);
        match self.call(&Call::Next { now }) {
            Some(Answer::Seen(places)) => {
                let pair = |place: Place| Seen::sharp([place.x, place.y]);
                places.into_iter().map(|place| place.map(pair)).collect()
            }
            _ => vec![None; self.points],
        }
    }

    fn restart(&mut self) {
        self.call(&Call::Restart);
    }
}

impl From<&Gray> for Picture {
    fn from(gray: &Gray) -> Self {
        let pixels = gray.values.iter();
        Self {
            width: gray.width as u32,
            height: gray.height as u32,
            pixels: pixels.map(|v| v.round().clamp(0.0, 255.0) as u8).collect(),
        }
    }
}
