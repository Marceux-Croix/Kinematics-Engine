//! The neural tracker for looks at the tips, as long as it is fast enough on this computer.

use neural::{Model, NeuralTracker};
use std::{
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    time::{Duration, Instant},
};
use vision::{Gray, Seen};

/// The network may slow a look by about this much.
const LONGEST: Duration = Duration::from_secs(1);

/// The network, and whether it took too long before.
#[derive(Clone)]
pub struct Network {
    pub model: Arc<Model>,
    /// Set when it took too long, so that later looks go without it.
    pub too_slow: Arc<AtomicBool>,
}

impl Network {
    /// Where these places of the picture `first` are in the picture `now`. `None` when the
    /// network is too slow here. `spent` is the time that the network took for this look.
    pub fn locate(
        &self,
        first: &Gray,
        places: &[[f64; 2]],
        now: &Gray,
        spent: &mut Duration,
    ) -> Option<Vec<Option<Seen>>> {
        if self.too_slow.load(Ordering::Relaxed) {
            return None;
        }
        let began = Instant::now();
        let mut tracker = NeuralTracker::new(self.model.clone(), Arc::new(Mutex::default()));
        let found = tracker.locate(first.clone(), places, now.clone());
        *spent += began.elapsed();
        if *spent > LONGEST {
            self.too_slow.store(true, Ordering::Relaxed);
        }
        Some(found)
    }
}
