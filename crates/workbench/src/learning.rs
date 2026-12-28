//! Runs the learning routine beside the control loop.

use device::{Camera, DeviceError, MotorBus, MotorId, MotorInfo, MotorState};
use estimator::{find_structure, fit, to_mechanism};
use learner::{Plan, watch_arm};
use mechanism::{Mechanism, MotorAddress};
use safety::GuardedBus;
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
    thread,
};
use vision::ClassicTracker;

/// Usual error of the point tracker, in pixels.
const TRACKING_NOISE: f64 = 0.4;

pub enum News {
    /// Share that is done, from 0 to 1.
    Progress(f64),
    Learned(Box<Mechanism>),
    Failed(String),
}

/// A learning run. It ends early when `cancel` is called.
pub struct Learning {
    pub news: mpsc::Receiver<News>,
    cancelled: Arc<AtomicBool>,
}

impl Learning {
    pub fn cancel(&self) {
        self.cancelled.store(true, Ordering::SeqCst);
    }
}

/// The guarded motors, until the learning is cancelled.
struct Cancellable {
    bus: GuardedBus,
    cancelled: Arc<AtomicBool>,
}

impl Cancellable {
    fn check(&self) -> Result<(), DeviceError> {
        if self.cancelled.load(Ordering::SeqCst) {
            return Err(DeviceError::Lost("learning was cancelled".into()));
        }
        Ok(())
    }
}

impl MotorBus for Cancellable {
    fn scan(&mut self) -> Result<Vec<MotorInfo>, DeviceError> {
        self.bus.scan()
    }
    fn read(&mut self, id: &MotorId) -> Result<MotorState, DeviceError> {
        self.check()?;
        self.bus.read(id)
    }
    fn set_goal(&mut self, id: &MotorId, position: f64) -> Result<(), DeviceError> {
        self.check()?;
        self.bus.set_goal(id, position)
    }
    fn set_caps(&mut self, id: &MotorId, speed: f64, torque: f64) -> Result<(), DeviceError> {
        self.bus.set_caps(id, speed, torque)
    }
    fn set_torque(&mut self, id: &MotorId, on: bool) -> Result<(), DeviceError> {
        self.bus.set_torque(id, on)
    }
}

pub fn start(bus: GuardedBus, mut cameras: Vec<Box<dyn Camera>>) -> Learning {
    let (tell, news) = mpsc::channel();
    let cancelled = Arc::<AtomicBool>::default();
    let mut bus = Cancellable {
        bus,
        cancelled: Arc::clone(&cancelled),
    };
    thread::spawn(move || {
        let progress = tell.clone();
        let result = learn(&mut bus, &mut cameras, &mut |done| {
            let _ = progress.send(News::Progress(done));
        });
        let _ = tell.send(match result {
            Ok(model) => News::Learned(Box::new(model)),
            Err(error) => News::Failed(error.to_string()),
        });
    });
    Learning { news, cancelled }
}

fn learn(
    bus: &mut dyn MotorBus,
    cameras: &mut [Box<dyn Camera>],
    progress: &mut dyn FnMut(f64),
) -> anyhow::Result<Mechanism> {
    let motors = bus.scan()?;
    // Watching takes most of the time; the rest is for solving.
    let seen = watch_arm(
        bus,
        cameras,
        &mut thread::sleep,
        &Plan::default(),
        &|| Box::<ClassicTracker>::default(),
        &mut |done| progress(0.9 * done),
    )?;
    progress(0.9);
    let fit = fit(
        &seen,
        &find_structure(&seen, TRACKING_NOISE),
        TRACKING_NOISE,
    )?;
    let names: Vec<MotorAddress> = motors
        .into_iter()
        .filter(|motor| motor.reports_position)
        .map(|motor| MotorAddress(motor.id.0))
        .collect();
    Ok(to_mechanism(&fit, &seen, &names))
}
