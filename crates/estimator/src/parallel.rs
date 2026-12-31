//! Runs independent pieces of work at the same time, on several processors.
//!
//! The threads live as long as the program (the thread pool of `rayon`). The solver shares out
//! thousands of small steps, and a new thread for each of them would cost more than the step. The
//! solver often runs inside other work that is already shared out. The pool then gives its pieces
//! to the threads that have nothing to do, so there are never more threads than processors.

use rayon::prelude::*;

/// The fewest small pieces that are worth another thread.
const FEWEST: usize = 8;

/// Runs `work` on every item and waits for all. It is for a few large pieces. The results come in
/// the order of the items, whichever ends first.
pub(crate) fn side_by_side<T: Sync, R: Send>(
    items: &[T],
    work: impl Fn(&T) -> R + Sync + Send,
) -> Vec<R> {
    items.par_iter().with_max_len(1).map(work).collect()
}

/// Does the same for many small pieces.
pub(crate) fn shared_out<T: Sync, R: Send>(
    items: &[T],
    work: impl Fn(&T) -> R + Sync + Send,
) -> Vec<R> {
    items.par_iter().with_min_len(FEWEST).map(work).collect()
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
        let sums = side_by_side(&[1, 2, 3, 4], |by| shared_out(&inner, |n| n * by));
        for (by, sum) in (1..).zip(sums) {
            assert_eq!(sum, inner.iter().map(|n| n * by).collect::<Vec<_>>());
        }
    }

    #[test]
    fn results_keep_the_order_of_the_items() {
        assert_eq!(side_by_side(&[3, 1, 2], |n| n * 10), [30, 10, 20]);
    }
}
