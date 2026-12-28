//! Writes the session record: goals, readings, stops and results.

use device::{CameraInfo, MotorBus, MotorId, MotorState};
use mechanism::Mechanism;
use safety::GuardedBus;
use session_log::{Event, SessionWriter};
use std::{
    path::Path,
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};

/// Readings are kept this often. The control loop itself runs faster.
const EVERY: Duration = Duration::from_millis(100);

pub struct Recorder {
    writer: Option<SessionWriter>,
    started: Instant,
    last_reading: Option<Duration>,
}

impl Recorder {
    /// Makes a new folder named after the present second.
    pub fn start(
        sessions: &Path,
        cameras: &[CameraInfo],
        motors: &GuardedBus,
    ) -> anyhow::Result<Self> {
        let second = SystemTime::now().duration_since(UNIX_EPOCH)?.as_secs();
        let folder = sessions.join(second.to_string());
        let writer = SessionWriter::create(&folder, motors.clone().scan()?, cameras.to_vec())?;
        Ok(Self {
            writer: Some(writer),
            ..Self::off()
        })
    }

    /// Keeps nothing.
    pub fn off() -> Self {
        Self {
            writer: None,
            started: Instant::now(),
            last_reading: None,
        }
    }

    pub fn goal(&mut self, motor: &MotorId, position: f64) {
        self.add(Event::Goal {
            motor: motor.clone(),
            position,
        });
    }

    pub fn readings(&mut self, states: &[MotorState]) {
        let now = self.started.elapsed();
        if self.last_reading.is_none_or(|last| now - last >= EVERY) {
            self.last_reading = Some(now);
            self.add(Event::Motors {
                states: states.to_vec(),
            });
        }
    }

    pub fn stopped(&mut self, reason: &str) {
        self.add(Event::Stopped {
            reason: reason.into(),
        });
    }

    pub fn model(&mut self, module: &str, model: &Mechanism) {
        let value = serde_json::to_value(model).unwrap_or_default();
        self.add(Event::Result {
            module: module.into(),
            value,
        });
    }

    /// A full disk must not stop the arm's control, so recording ends instead.
    fn add(&mut self, event: Event) {
        let time = self.started.elapsed();
        if let Some(writer) = &mut self.writer {
            let written = writer.add(time, event).and_then(|()| writer.flush());
            if let Err(error) = written {
                eprintln!("The session record ended: {error}");
                self.writer = None;
            }
        }
    }
}
