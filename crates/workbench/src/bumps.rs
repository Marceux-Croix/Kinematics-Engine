//! Watches for cameras that were moved, and finds their new place.

use crate::pictures::SharedCamera;
use device::Camera;
use learner::{find_camera, is_bumped};
use mechanism::{CameraModel, Mechanism};
use std::{
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
    thread,
    time::Duration,
};
use vision::{Gray, Steady, average};

const EVERY: Duration = Duration::from_secs(2);
const PICTURES: usize = 3;
/// Looks in a row that must show the bump. A person may walk through the picture.
const LOOKS: u32 = 2;

pub struct BumpWatch {
    cameras: Vec<SharedCamera>,
    steady: Arc<Mutex<Vec<Steady>>>,
    /// Off while the learning uses the cameras.
    on: Arc<AtomicBool>,
    bumped: mpsc::Receiver<usize>,
    found: Option<mpsc::Receiver<Found>>,
}

/// The new places of the cameras that were asked for, or why one was not found.
pub type Found = Result<Vec<(usize, CameraModel)>, String>;

impl BumpWatch {
    pub fn start(cameras: Vec<SharedCamera>) -> std::io::Result<Self> {
        let steady = Arc::<Mutex<Vec<Steady>>>::default();
        let on = Arc::<AtomicBool>::default();
        let (tell, bumped) = mpsc::channel();
        let watch = (steady.clone(), on.clone(), cameras.clone());
        thread::Builder::new()
            .name("bump watch".into())
            .spawn(move || {
                let (steady, on, mut cameras) = watch;
                let mut strikes = vec![0; cameras.len()];
                loop {
                    thread::sleep(EVERY);
                    if !on.load(Ordering::SeqCst) {
                        strikes.fill(0);
                        continue;
                    }
                    for (index, camera) in cameras.iter_mut().enumerate() {
                        let Some(now) = look(camera) else { continue };
                        let steady = steady.lock().expect("no panic while locked");
                        let moved = steady
                            .get(index)
                            .is_some_and(|first| is_bumped(first, &now));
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
            bumped,
            found: None,
        })
    }

    pub fn learned(&self, steady: Vec<Steady>) {
        *self.steady.lock().expect("no panic while locked") = steady;
    }

    pub fn watch(&self, on: bool) {
        self.on.store(on, Ordering::SeqCst);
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

    pub fn is_looking(&self) -> bool {
        self.found.is_some()
    }

    pub fn found(&mut self) -> Option<Found> {
        let found = self.found.as_ref()?.try_recv().ok()?;
        self.found = None;
        Some(found)
    }
}

fn look(camera: &mut SharedCamera) -> Option<Gray> {
    let frames: Result<Vec<_>, _> = (0..PICTURES).map(|_| camera.capture()).collect();
    frames.ok().map(|frames| average(&frames))
}
