//! Counts how long the parts of a run take, so that the time for drawing the simulated
//! pictures can be left out.

use device::{Camera, CameraInfo, DeviceError, Frame};
use estimator::{Fit, Observations};
use learner::Explorer;
use std::{
    sync::{Arc, Mutex},
    thread,
    time::{Duration, Instant},
};

/// Time spent so far. Copies share it. Time in which several of them work counts once.
#[derive(Clone, Default)]
pub struct Spent(Arc<Mutex<Work>>);

#[derive(Default)]
struct Work {
    done: Duration,
    /// How many work now, and since when at least one does.
    at_work: usize,
    since: Option<Instant>,
}

impl Spent {
    fn on<T>(&self, work: impl FnOnce() -> T) -> T {
        self.change(|now| {
            now.at_work += 1;
            now.since.get_or_insert_with(Instant::now);
        });
        let result = work();
        self.change(|now| {
            now.at_work -= 1;
            if now.at_work == 0
                && let Some(since) = now.since.take()
            {
                now.done += since.elapsed();
            }
        });
        result
    }

    fn change(&self, change: impl FnOnce(&mut Work)) {
        change(&mut self.0.lock().expect("no panic while locked"));
    }

    pub fn time(&self) -> Duration {
        self.0.lock().expect("no panic while locked").done
    }
}

/// Lets a simulated machine need as long for its moves as a real one, so that the whole run
/// takes the time that a person would wait. The time for drawing pictures is taken back
/// from the next waits, because a real camera draws nothing.
pub struct RealTime {
    drawing: Spent,
    drawn: Duration,
    /// Drawing time that no wait has made up for yet.
    debt: Duration,
}

impl RealTime {
    pub fn new(drawing: Spent) -> Self {
        Self {
            drawing,
            drawn: Duration::ZERO,
            debt: Duration::ZERO,
        }
    }

    pub fn wait(&mut self, time: Duration) {
        let drawn = self.drawing.time();
        self.debt += drawn - self.drawn;
        self.drawn = drawn;
        let left = time.saturating_sub(self.debt);
        self.debt = self.debt.saturating_sub(time);
        thread::sleep(left);
    }

    /// Drawing time that is still part of the run.
    pub fn debt(&self) -> Duration {
        self.debt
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

    fn planned(&mut self) -> Option<Vec<f64>> {
        self.0.planned()
    }

    // The learning routine also corrects the followed places with the answer.
    fn answer(&mut self) -> Option<Fit> {
        self.0.answer()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn two_cameras_that_draw_together_count_once() {
        let spent = Spent::default();
        let begun = Instant::now();
        thread::scope(|scope| {
            for _ in 0..2 {
                scope.spawn(|| spent.on(|| thread::sleep(Duration::from_millis(60))));
            }
        });
        assert!(spent.time() >= Duration::from_millis(60) && spent.time() <= begun.elapsed());
    }
}
