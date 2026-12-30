//! Time for the simulated world: real time, or time that a test advances.

use std::{
    sync::{
        Arc,
        atomic::{AtomicU64, Ordering},
    },
    time::{Duration, Instant},
};

/// The time source of the simulation.
#[derive(Clone, Debug)]
pub enum Clock {
    /// Time since the given start, as the computer measures it.
    Real(Instant),
    /// Nanoseconds that only `wait` moves forward.
    Manual(Arc<AtomicU64>),
}

impl Clock {
    /// Returns a clock that follows real time.
    pub fn real() -> Self {
        Self::Real(Instant::now())
    }

    /// Returns a clock for tests, which starts at zero.
    pub fn manual() -> Self {
        Self::Manual(Arc::default())
    }

    /// Returns the time since the clock started.
    pub fn now(&self) -> Duration {
        match self {
            Self::Real(start) => start.elapsed(),
            Self::Manual(nanos) => Duration::from_nanos(nanos.load(Ordering::SeqCst)),
        }
    }

    /// Advances a manual clock. A real clock sleeps instead.
    pub fn wait(&self, time: Duration) {
        match self {
            Self::Real(_) => std::thread::sleep(time),
            Self::Manual(nanos) => {
                nanos.fetch_add(time.as_nanos() as u64, Ordering::SeqCst);
            }
        }
    }
}
