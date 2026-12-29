//! Threads for the network that let the control loop go first.

use ort::environment::ThreadManager;
use std::thread::{self, JoinHandle};
use vision::step_back;

pub(crate) struct QuietThreads;

impl ThreadManager for QuietThreads {
    type Thread = JoinHandle<()>;

    fn create(&self, work: impl FnOnce() + Send + 'static) -> ort::Result<Self::Thread> {
        Ok(thread::spawn(move || {
            step_back();
            work();
        }))
    }

    fn join(thread: Self::Thread) -> ort::Result<()> {
        // A thread that failed has already told the session.
        let _ = thread.join();
        Ok(())
    }
}
