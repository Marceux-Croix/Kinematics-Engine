//! How many processors heavy work may take.

use std::thread;

/// All but one. The control loop must answer the safety process in time while the program
/// learns.
pub fn workers() -> usize {
    let all = thread::available_parallelism().map_or(1, usize::from);
    all.saturating_sub(1).max(1)
}
