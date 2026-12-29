//! How many processors heavy work may take, and how it steps back for the control loop.

use std::thread;
use thread_priority::{ThreadPriority, set_current_thread_priority};

/// All but one. The control loop must answer the safety process in time while the program
/// learns.
pub fn workers() -> usize {
    let all = thread::available_parallelism().map_or(1, usize::from);
    all.saturating_sub(1).max(1)
}

/// Lets every other thread go before this one. Heavy work calls it on its own threads. The
/// machine may move meanwhile, and the control loop has to answer in time.
pub fn step_back() {
    // Without the right to do so the work goes on as usual.
    let _ = set_current_thread_priority(ThreadPriority::Min);
}
