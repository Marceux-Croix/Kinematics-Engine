//! One look at the tips, beside the control loop: takes a picture with each camera
//! and finds where the tips really are.

use crate::{
    correcting::size,
    looking::{FirstLook, sightings},
    pictures::SharedCamera,
};
use device::Camera;
use mechanism::Mechanism;
use motion::{Sighted, find_tips, sight_tip};
use neural::Model;
use std::{
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
    thread,
    time::{Duration, Instant},
};
use vision::{Steady, average};

/// Pictures averaged for one look.
const PICTURES: usize = 3;

/// What one look at the tips needs.
pub struct TipLook {
    /// The learned machine.
    pub model: Mechanism,
    /// The cameras, and `false` for one that was moved.
    pub cameras: Vec<(SharedCamera, bool)>,
    /// The first picture of each camera from the learning run.
    pub first: Arc<Mutex<Vec<Steady>>>,
    /// Joint positions of the first pictures.
    pub reference: Vec<f64>,
    /// Present joint positions.
    pub joints: Vec<f64>,
    /// Numbers of the tips in `find_tips`.
    pub tips: Vec<usize>,
    /// The neural tracker, when its files are there.
    pub network: Option<Arc<Model>>,
    /// Set when a look with the network took too long, so that later ones go without.
    pub too_slow: Arc<AtomicBool>,
}

/// A look may slow a move by about this much.
const LONGEST: Duration = Duration::from_secs(1);

impl TipLook {
    /// One entry for each tip: where the cameras see it, if they can tell.
    pub fn start(self) -> mpsc::Receiver<Vec<Option<Sighted>>> {
        let (tell, seen) = mpsc::channel();
        thread::spawn(move || {
            let _ = tell.send(self.look());
        });
        seen
    }

    /// Takes the pictures and finds each tip. It blocks while it works.
    fn look(mut self) -> Vec<Option<Sighted>> {
        let now: Vec<_> = self
            .cameras
            .iter_mut()
            .map(|(camera, usable)| {
                let frames: Result<Vec<_>, _> = (0..PICTURES).map(|_| camera.capture()).collect();
                frames
                    .ok()
                    .filter(|_| *usable)
                    .map(|frames| average(&frames))
            })
            .collect();
        let all = find_tips(&self.model);
        let tips: Vec<_> = self.tips.iter().filter_map(|&n| all.get(n)).collect();
        if tips.len() != self.tips.len() {
            return vec![None; self.tips.len()];
        }
        let tips: Vec<_> = tips.into_iter().copied().collect();
        let steady = self.first.lock().expect("no panic while locked");
        let first = FirstLook {
            cameras: &steady,
            joints: &self.reference,
        };
        let slow = self.too_slow.load(Ordering::Relaxed);
        let network = self.network.as_ref().filter(|_| !slow);
        let began = Instant::now();
        let seen = sightings(&self.model, &first, &now, &self.joints, &tips, network);
        if network.is_some() && began.elapsed() > LONGEST {
            self.too_slow.store(true, Ordering::Relaxed);
        }
        let size = size(&self.model);
        tips.iter()
            .zip(seen)
            .map(|(tip, seen)| sight_tip(&self.model, tip, &self.joints, &seen, size))
            .collect()
    }
}
