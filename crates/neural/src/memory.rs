//! Keeps the memory low that the system holds back for the program.
//!
//! The usual Linux library keeps a separate pool of freed memory for almost every thread. The
//! network and the search for the machine use many threads and large blocks, so most of the memory
//! of a learning run was in such pools and not in use. With few pools, the threads share the
//! freed blocks. The results are the same.

/// Lets the system keep one pool for each processor. Usual are eight. On other systems this does
/// nothing. It works best before the program starts many threads.
///
/// On four processors, a learning run then needed 1.7 GB and not 2.7 GB, and took 2% longer. With
/// two pools it needed 1.6 GB and took 11% longer, because threads waited for each other.
pub(crate) fn use_few_pools() {
    #[cfg(all(target_os = "linux", target_env = "gnu"))]
    {
        let processors = std::thread::available_parallelism().map_or(1, usize::from);
        let pools = libc::c_int::try_from(processors).unwrap_or(libc::c_int::MAX);
        // SAFETY: the call only sets a number inside the memory library, and it may be made at
        // any time and from any thread. When it fails, everything stays as it was.
        unsafe {
            libc::mallopt(libc::M_ARENA_MAX, pools);
        }
    }
}
