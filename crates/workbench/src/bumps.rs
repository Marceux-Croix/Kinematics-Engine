//! Watches for cameras that were moved, and finds their new place.

use crate::pictures::SharedCamera;
use device::Camera;
use learner::{find_camera, is_bumped_at_rest};
use mechanism::{CameraModel, Mechanism};
use std::{
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicU64, Ordering},
        mpsc,
    },
    thread,
    time::Duration,
};
use vision::{Gray, Steady, average};

/// Time between two looks.
const EVERY: Duration = Duration::from_secs(2);
/// Pictures averaged for one look.
const PICTURES: usize = 3;
/// Looks in a row that must show the bump. A person may walk through the picture.
const LOOKS: u32 = 2;

/// A thread that watches the cameras, and the search for the new place of one.
pub struct BumpWatch {
    cameras: Vec<SharedCamera>,
    steady: Arc<Mutex<Vec<Steady>>>,
    /// Off while the learning uses the cameras.
    on: Arc<AtomicBool>,
    /// Goes up while the arm moves, so that each rest has a number of its own.
    rest: Arc<AtomicU64>,
    bumped: mpsc::Receiver<usize>,
    found: Option<mpsc::Receiver<Found>>,
}

/// The new places of the cameras that were asked for, or why one was not found.
pub type Found = Result<Vec<(usize, CameraModel)>, String>;

impl BumpWatch {
    /// Starts the watching thread. It looks only after `watch(true)`.
    pub fn start(cameras: Vec<SharedCamera>) -> std::io::Result<Self> {
        let steady = Arc::<Mutex<Vec<Steady>>>::default();
        let on = Arc::<AtomicBool>::default();
        let (tell, bumped) = mpsc::channel();
        let rest = Arc::<AtomicU64>::default();
        let watch = (steady.clone(), on.clone(), rest.clone(), cameras.clone());
        thread::Builder::new()
            .name("bump watch".into())
            .spawn(move || {
                let (steady, on, rest, mut cameras) = watch;
                let mut strikes = vec![0; cameras.len()];
                // What each camera saw when the present rest began.
                let mut resting: Vec<Option<(u64, Steady)>> =
                    cameras.iter().map(|_| None).collect();
                loop {
                    thread::sleep(EVERY);
                    if !on.load(Ordering::SeqCst) {
                        strikes.fill(0);
                        continue;
                    }
                    for (index, camera) in cameras.iter_mut().enumerate() {
                        let number = rest.load(Ordering::SeqCst);
                        let Some(now) = look(camera) else { continue };
                        if rest.load(Ordering::SeqCst) != number {
                            continue;
                        }
                        let own = &mut resting[index];
                        if own.as_ref().is_none_or(|(old, _)| *old != number) {
                            strikes[index] = 0;
                            *own = Some((number, Steady::new(now.clone(), |_, _| false)));
                        }
                        let steady = steady.lock().expect("no panic while locked");
                        let seen = steady.get(index).zip(own.as_ref());
                        let moved = seen
                            .is_some_and(|(first, (_, rest))| is_bumped_at_rest(first, rest, &now));
                        strikes[index] = if moved { strikes[index] + 1 } else { 0 };
                        if strikes[index] == LOOKS && tell.send(index).is_err() {
                            return;
                        }
                    }
                }
            })?;
        Ok(Self {
            cameras,
            steady,
            on,
            rest,
            bumped,
            found: None,
        })
    }

    /// Takes the first pictures of a learning run, to compare with.
    pub fn learned(&self, steady: Vec<Steady>) {
        *self.steady.lock().expect("no panic while locked") = steady;
    }

    /// The first picture of each camera, from where it stands now.
    pub fn first_pictures(&self) -> Arc<Mutex<Vec<Steady>>> {
        self.steady.clone()
    }

    /// Turns the watching on or off. Off also ends the present rest of the arm.
    pub fn watch(&self, on: bool) {
        self.on.store(on, Ordering::SeqCst);
        if !on {
            self.rest.fetch_add(1, Ordering::SeqCst);
        }
    }

    /// A camera that was just seen to be bumped.
    pub fn news(&self) -> Option<usize> {
        self.bumped.try_recv().ok()
    }

    /// Looks for the new place of the given cameras, beside the control loop. The
    /// arm must rest at the pose of the first pictures.
    pub fn look_again(&mut self, which: Vec<usize>, model: Mechanism, joints: Vec<f64>) {
        let (tell, found) = mpsc::channel();
        let (steady, mut cameras) = (self.steady.clone(), self.cameras.clone());
        thread::spawn(move || {
            let mut steady = steady.lock().expect("no panic while locked");
            let mut find = |camera: usize| -> Result<(usize, CameraModel), String> {
                let now = look(&mut cameras[camera]).ok_or("The camera gives no picture.")?;
                let old = &model.cameras[camera];
                let new = find_camera(&model, old, &joints, &steady[camera], &now)
                    .map_err(|error| error.to_string())?;
                steady[camera] = Steady::new(now, |_, _| false);
                Ok((camera, new))
            };
            let _ = tell.send(which.into_iter().map(&mut find).collect());
        });
        self.found = Some(found);
    }

    /// Whether a search for a new place runs.
    pub fn is_looking(&self) -> bool {
        self.found.is_some()
    }

    /// The result of the search, once.
    pub fn found(&mut self) -> Option<Found> {
        let found = self.found.as_ref()?.try_recv().ok()?;
        self.found = None;
        Some(found)
    }
}

/// The average of some pictures of one camera. `None` when it gives no picture.
fn look(camera: &mut SharedCamera) -> Option<Gray> {
    let frames: Result<Vec<_>, _> = (0..PICTURES).map(|_| camera.capture()).collect();
    frames.ok().map(|frames| average(&frames))
}
