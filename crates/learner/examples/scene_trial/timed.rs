//! Counts how long the parts of a run take, so that the time for drawing the simulated
//! pictures can be left out.

use device::{Camera, CameraInfo, DeviceError, Frame};
use estimator::Observations;
use learner::Explorer;
use std::{
    sync::{
        Arc,
        atomic::{AtomicU64, Ordering},
    },
    time::{Duration, Instant},
};

/// Time spent so far. Copies share it.
#[derive(Clone, Default)]
pub struct Spent(Arc<AtomicU64>);

impl Spent {
    fn on<T>(&self, work: impl FnOnce() -> T) -> T {
        let begun = Instant::now();
        let result = work();
        let nanos = begun.elapsed().as_nanos() as u64;
        self.0.fetch_add(nanos, Ordering::Relaxed);
        result
    }

    pub fn time(&self) -> Duration {
        Duration::from_nanos(self.0.load(Ordering::Relaxed))
    }
}

/// A camera whose time for each picture is counted.
pub struct TimedCamera<C>(pub C, pub Spent);

impl<C: Camera> Camera for TimedCamera<C> {
    fn info(&self) -> CameraInfo {
        self.0.info()
    }

    fn capture(&mut self) -> Result<Frame, DeviceError> {
        let Self(camera, spent) = self;
        spent.on(|| camera.capture())
    }
}

/// An explorer whose time for each choice is counted.
pub struct TimedExplorer<E>(pub E, pub Spent);

impl<E: Explorer> Explorer for TimedExplorer<E> {
    fn next(&mut self, seen: &Observations, reach: f64) -> Option<Vec<f64>> {
        let Self(explorer, spent) = self;
        spent.on(|| explorer.next(seen, reach))
    }

    fn farther(&mut self, seen: &Observations, widest: f64) -> Option<Vec<f64>> {
        let Self(explorer, spent) = self;
        spent.on(|| explorer.farther(seen, widest))
    }
}
