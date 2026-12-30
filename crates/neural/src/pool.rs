//! Spreads a list of jobs over several copies of a worker, one thread for each copy.
//!
//! The network uses it: one run on one processor for each job is much faster than one run
//! on all processors, and it gives the same numbers.

use std::{
    panic::resume_unwind,
    sync::{
        Mutex,
        atomic::{AtomicUsize, Ordering},
    },
    thread,
};
use vision::step_back;

/// Does `work` for each item and gives the results in the order of the items. Each thread
/// holds one of the `workers` for one item at a time, so callers on other threads can share
/// them. The threads run at the lowest priority. A single item runs on the calling thread.
pub(crate) fn spread<W: Send, T: Sync, R: Send>(
    workers: &[Mutex<W>],
    items: &[T],
    work: impl Fn(&mut W, &T) -> R + Sync,
) -> Vec<R> {
    let next = AtomicUsize::new(0);
    // Takes items until none is left, and notes the number of each with its result.
    let take = |worker: &Mutex<W>| {
        let mut done = vec![];
        loop {
            let index = next.fetch_add(1, Ordering::Relaxed);
            let Some(item) = items.get(index) else {
                return done;
            };
            let mut worker = worker.lock().expect("no panic while locked");
            done.push((index, work(&mut worker, item)));
        }
    };
    if items.len() <= 1 {
        return take(&workers[0]).into_iter().map(|(_, r)| r).collect();
    }
    let mut done = thread::scope(|scope| {
        let threads: Vec<_> = workers
            .iter()
            .take(items.len())
            .map(|worker| {
                let take = &take;
                scope.spawn(move || {
                    step_back();
                    take(worker)
                })
            })
            .collect();
        threads
            .into_iter()
            .flat_map(|thread| thread.join().unwrap_or_else(|panic| resume_unwind(panic)))
            .collect::<Vec<_>>()
    });
    done.sort_by_key(|(index, _)| *index);
    done.into_iter().map(|(_, result)| result).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn results_come_in_the_order_of_the_items_and_each_item_runs_once() {
        let workers = [Mutex::new(0), Mutex::new(0), Mutex::new(0)];
        let items: Vec<usize> = (0..40).collect();
        let doubled = spread(&workers, &items, |count, item| {
            *count += 1;
            item * 2
        });
        assert_eq!(doubled, (0..40).map(|item| item * 2).collect::<Vec<_>>());
        let runs: usize = workers.iter().map(|w| *w.lock().unwrap()).sum();
        assert_eq!(runs, items.len());
    }

    #[test]
    fn no_item_gives_no_result() {
        assert!(spread(&[Mutex::new(())], &[0; 0], |(), item| *item).is_empty());
    }
}
