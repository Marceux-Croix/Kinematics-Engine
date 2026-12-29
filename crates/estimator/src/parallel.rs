//! Runs independent pieces of work at the same time.

use std::thread;

/// The results come in the order of the items, whichever ends first.
pub(crate) fn side_by_side<T: Sync, R: Send>(items: &[T], work: impl Fn(&T) -> R + Sync) -> Vec<R> {
    let work = &work;
    thread::scope(|scope| {
        let running: Vec<_> = items
            .iter()
            .map(|item| scope.spawn(move || work(item)))
            .collect();
        running
            .into_iter()
            .map(|thread| thread.join().expect("the work does not panic"))
            .collect()
    })
}

/// The same for many small pieces: no more threads than the computer has processors.
pub(crate) fn shared_out<T: Sync, R: Send>(items: &[T], work: impl Fn(&T) -> R + Sync) -> Vec<R> {
    let threads = thread::available_parallelism().map_or(4, |count| count.get());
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
    fn results_keep_the_order_of_the_items() {
        assert_eq!(side_by_side(&[3, 1, 2], |n| n * 10), [30, 10, 20]);
    }
}
