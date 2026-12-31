//! The thread that reads a camera all the time and keeps only the newest picture, so that no old
//! picture waits in a buffer.

use crate::{
    locks::Locks,
    source::{Pixels, Source},
};
use std::{
    sync::{
        Arc, Condvar, Mutex,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
    thread,
    time::{Duration, Instant},
};

/// The waits of the capture thread.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Timing {
    /// Time in which the camera sets focus and exposure by itself, before they are locked.
    pub settle: Duration,
    /// A camera that gives no picture for this long is lost.
    pub silence: Duration,
    /// Longest wait for the camera to start, which includes a question to the user.
    pub start: Duration,
}

impl Default for Timing {
    fn default() -> Self {
        Self {
            settle: Duration::from_secs(3),
            silence: Duration::from_secs(3),
            start: Duration::from_secs(90),
        }
    }
}

/// The newest picture and what is known of the camera.
#[derive(Default)]
struct Newest {
    /// Number of pictures so far.
    count: u64,
    picture: Option<(Instant, Arc<Pixels>)>,
    /// Why the camera is gone.
    gone: Option<String>,
}

type Shared = Arc<(Mutex<Newest>, Condvar)>;

/// A running capture thread. Dropping it ends the thread.
pub(crate) struct Capture {
    shared: Shared,
    stop: Arc<AtomicBool>,
    silence: Duration,
}

/// What is known once the camera has started and settled.
pub(crate) struct Started {
    pub size: [u32; 2],
    pub locks: Locks,
}

impl Capture {
    /// Opens the camera on a new thread, lets it settle and locks it.
    pub(crate) fn start(
        timing: Timing,
        open: impl FnOnce() -> Result<Box<dyn Source>, String> + Send + 'static,
    ) -> Result<(Self, Started), String> {
        let shared = Shared::default();
        let stop = Arc::new(AtomicBool::new(false));
        let (report, reported) = mpsc::channel();
        let (theirs, stopping) = (shared.clone(), stop.clone());
        thread::spawn(move || {
            let gone = match open() {
                Ok(source) => run(source, timing, &theirs, &stopping, &report),
                Err(why) => why,
            };
            let _ = report.send(Err(gone.clone()));
            theirs.0.lock().expect("no panic while locked").gone = Some(gone);
            theirs.1.notify_all();
        });
        let capture = Self {
            shared,
            stop,
            silence: timing.silence,
        };
        match reported.recv_timeout(timing.start + timing.settle) {
            Ok(Ok(started)) => Ok((capture, started)),
            Ok(Err(why)) => Err(why),
            Err(_) => Err("the camera did not start in time".into()),
        }
    }

    /// The first picture whose whole exposure can lie after this call, with the time at which it
    /// arrived.
    pub(crate) fn after_now(&self) -> Result<(Instant, Arc<Pixels>), String> {
        let (lock, arrived) = &*self.shared;
        let newest = lock.lock().expect("no panic while locked");
        // The next picture may have been exposed before this call, so the one after it is taken.
        let wanted = newest.count + 2;
        let (newest, waited) = arrived
            .wait_timeout_while(newest, self.silence, |now| {
                now.count < wanted && now.gone.is_none()
            })
            .expect("no panic while locked");
        if let Some(why) = &newest.gone {
            return Err(why.clone());
        }
        match &newest.picture {
            Some((time, pixels)) if !waited.timed_out() => Ok((*time, pixels.clone())),
            _ => Err("no picture arrived; is the camera still connected?".into()),
        }
    }
}

impl Drop for Capture {
    fn drop(&mut self) {
        // Not joined: a system call that hangs must not hang the program.
        self.stop.store(true, Ordering::SeqCst);
    }
}

/// Reads pictures until told to stop or until the camera is gone. Returns why it ended.
fn run(
    mut source: Box<dyn Source>,
    timing: Timing,
    shared: &Shared,
    stop: &AtomicBool,
    report: &mpsc::Sender<Result<Started, String>>,
) -> String {
    let size = source.size();
    let mut first: Option<Instant> = None;
    let mut last = Instant::now();
    let mut settled = false;
    while !stop.load(Ordering::SeqCst) {
        let pixels = match source.read(Duration::from_millis(200)) {
            Ok(Some(pixels)) => pixels,
            Ok(None) => {
                // The first picture can take much longer than the others.
                let limit = match first {
                    Some(_) => timing.silence,
                    None => timing.start,
                };
                if last.elapsed() < limit {
                    continue;
                }
                return "the camera gives no picture".into();
            }
            Err(why) => return why,
        };
        last = Instant::now();
        let began = *first.get_or_insert(last);
        {
            let mut newest = shared.0.lock().expect("no panic while locked");
            newest.count += 1;
            newest.picture = Some((last, Arc::new(pixels)));
        }
        shared.1.notify_all();
        if !settled && began.elapsed() >= timing.settle {
            settled = true;
            let locks = source.lock();
            if report.send(Ok(Started { size, locks })).is_err() {
                break;
            }
            last = Instant::now();
        }
    }
    "the camera was closed".into()
}
