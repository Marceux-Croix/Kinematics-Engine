//! Runs independent pieces of work at the same time, on several threads.
//!
//! The number of busy threads is counted, because the solver itself divides its work and often
//! runs inside other work that is already divided. Without the count there would be many more
//! threads than processors.

use std::{
    sync::atomic::{AtomicIsize, Ordering},
    thread,
};

/// Threads that calculate now, in the whole program. The thread that began counts too.
static BUSY: AtomicIsize = AtomicIsize::new(1);

/// Changes the count of busy threads for as long as it lives. The number is the change.
struct Busy(isize);

impl Busy {
    /// Adds `count`, which can be negative, to the number of busy threads.
    fn new(count: isize) -> Self {
        BUSY.fetch_add(count, Ordering::Relaxed);
        Self(count)
    }
}

impl Drop for Busy {
    fn drop(&mut self) {
        BUSY.fetch_sub(self.0, Ordering::Relaxed);
    }
}

/// Returns how many threads the computer can run at the same time, or 4 when it does not say.
fn processors() -> usize {
    thread::available_parallelism().map_or(4, |count| count.get())
}

/// Runs `work` on every item, each on a thread of its own, and waits for all. The results come
/// in the order of the items, whichever ends first.
pub(crate) fn side_by_side<T: Sync, R: Send>(items: &[T], work: impl Fn(&T) -> R + Sync) -> Vec<R> {
    let work = &work;
    // The thread that calls this only waits, so it does not count as busy.
    let _waits = Busy::new(-1);
    thread::scope(|scope| {
        let running: Vec<_> = items
            .iter()
            .map(|item| {
                // Its processor is free for the others as soon as this one ends.
                let works = Busy::new(1);
                scope.spawn(move || {
                    let _works = works;
                    work(item)
                })
            })
            .collect();
        running
            .into_iter()
            .map(|thread| thread.join().expect("the work does not panic"))
            .collect()
    })
}

/// Does the same for many small pieces, with no more threads than the computer has processors.
pub(crate) fn shared_out<T: Sync, R: Send>(items: &[T], work: impl Fn(&T) -> R + Sync) -> Vec<R> {
    in_shares(items, processors(), work)
}

/// Does the same with only the processors that nothing else in this crate uses now. When there
/// are none, the calling thread does the work itself. It is for work inside other work that may
/// already run side by side.
pub(crate) fn on_free_processors<T: Sync, R: Send>(
    items: &[T],
    work: impl Fn(&T) -> R + Sync,
) -> Vec<R> {
    let busy = usize::try_from(BUSY.load(Ordering::Relaxed)).unwrap_or(0);
    let free = processors().saturating_sub(busy);
    match free {
        0 => items.iter().map(work).collect(),
        _ => in_shares(items, 1 + free, work),
    }
}

/// Divides the items into at most `threads` parts of nearly the same size, and gives each part
/// a thread.
fn in_shares<T: Sync, R: Send>(
    items: &[T],
    threads: usize,
    work: impl Fn(&T) -> R + Sync,
) -> Vec<R> {
    let shares: Vec<&[T]> = items.chunks(items.len().div_ceil(threads).max(1)).collect();
    let done = side_by_side(&shares, |share| share.iter().map(&work).collect::<Vec<R>>());
    done.into_iter().flatten().collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn many_small_pieces_keep_their_order() {
        let items: Vec<usize> = (0..1000).collect();
        assert_eq!(
            shared_out(&items, |n| n + 1),
            (1..=1000).collect::<Vec<_>>()
        );
        assert!(shared_out(&[], |n: &usize| *n).is_empty());
    }

    #[test]
    fn work_inside_of_other_work_keeps_its_order_too() {
        let inner: Vec<usize> = (0..100).collect();
        let sums = side_by_side(&[1, 2, 3, 4], |by| on_free_processors(&inner, |n| n * by));
        for (by, sum) in (1..).zip(sums) {
            assert_eq!(sum, inner.iter().map(|n| n * by).collect::<Vec<_>>());
        }
    }

    #[test]
    fn results_keep_the_order_of_the_items() {
        assert_eq!(side_by_side(&[3, 1, 2], |n| n * 10), [30, 10, 20]);
    }
}
