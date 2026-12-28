//! Time for the simulated world: real time, or time that a test advances.

use std::{
    sync::{
        Arc,
        atomic::{AtomicU64, Ordering},
    },
    time::{Duration, Instant},
};

#[derive(Clone, Debug)]
pub enum Clock {
    Real(Instant),
    Manual(Arc<AtomicU64>),
}

impl Clock {
    pub fn real() -> Self {
        Self::Real(Instant::now())
    }

    pub fn manual() -> Self {
        Self::Manual(Arc::default())
    }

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
