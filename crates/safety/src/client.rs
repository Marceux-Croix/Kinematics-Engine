//! The core's side: a motor bus that asks the safety process for everything.

use crate::messages::{Mode, Report, Request};
use device::{
    DeviceError, InputBus, InputInfo, MotorBus, MotorId, MotorInfo, MotorState, OutputBus,
    OutputInfo, Reading,
};
use std::{
    io::{BufRead, BufReader, Write},
    process::{Child, ChildStdin, Command, Stdio},
    sync::{Arc, Condvar, Mutex, MutexGuard},
    thread,
    time::Duration,
};

/// Clones share one safety process.
#[derive(Clone)]
pub struct GuardedBus {
    shared: Arc<Shared>,
}

struct Shared {
    child: Mutex<Child>,
    requests: Mutex<ChildStdin>,
    latest: Mutex<Latest>,
    news: Condvar,
}

struct Latest {
    motors: Option<Vec<MotorInfo>>,
    states: Vec<MotorState>,
    outputs: Vec<OutputInfo>,
    inputs: Vec<InputInfo>,
    values: Vec<(String, f64)>,
    readings: Vec<Reading>,
    cycled: bool,
    mode: Mode,
    reason: Option<String>,
    lost: Option<String>,
}

const START_TIME: Duration = Duration::from_secs(10);

impl GuardedBus {
    /// Starts the safety process with the given command.
    pub fn start(mut command: Command) -> Result<Self, DeviceError> {
        let lost = |error: std::io::Error| DeviceError::Lost(error.to_string());
        let mut child = command
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .map_err(lost)?;
        let requests = child.stdin.take().expect("input is piped");
        let reports = BufReader::new(child.stdout.take().expect("output is piped"));
        let shared = Arc::new(Shared {
            child: Mutex::new(child),
            requests: Mutex::new(requests),
            latest: Mutex::new(Latest {
                motors: None,
                states: vec![],
                outputs: vec![],
                inputs: vec![],
                values: vec![],
                readings: vec![],
                cycled: false,
                mode: Mode::Locked,
                reason: None,
                lost: None,
            }),
            news: Condvar::new(),
        });
        let listener = shared.clone();
        thread::spawn(move || {
            for line in reports.lines().map_while(Result::ok) {
                if let Ok(report) = serde_json::from_str(&line) {
                    listener.latest().take(report);
                    listener.news.notify_all();
                }
            }
            let mut latest = listener.latest();
            let ended = || "the safety process ended".into();
            latest.lost.get_or_insert_with(ended);
            listener.news.notify_all();
        });
        let bus = Self { shared };
        let waiting = |latest: &mut Latest| {
            latest.lost.is_none() && (latest.motors.is_none() || !latest.cycled)
        };
        let (latest, timeout) = bus
            .shared
            .news
            .wait_timeout_while(bus.shared.latest(), START_TIME, waiting)
            .expect("no thread panics while it holds the lock");
        if let Some(reason) = &latest.lost {
            return Err(DeviceError::Lost(reason.clone()));
        }
        if timeout.timed_out() {
            return Err(DeviceError::Lost(
                "the safety process does not start".into(),
            ));
        }
        drop(latest);
        Ok(bus)
    }

    /// Must be called at least every 100 ms while the arm moves.
    pub fn say_alive(&self) -> Result<(), DeviceError> {
        self.ask(&Request::Alive)
    }

    /// Call this only when a person has just confirmed it.
    pub fn area_is_clear(&self) -> Result<(), DeviceError> {
        self.ask(&Request::AreaIsClear)
    }

    pub fn stop(&self) -> Result<(), DeviceError> {
        self.ask(&Request::Stop)
    }

    /// Lets a person move the arm by hand. Call this only when a person asked.
    pub fn guide(&self) -> Result<(), DeviceError> {
        self.ask(&Request::Guide)
    }

    pub fn end_guide(&self) -> Result<(), DeviceError> {
        self.ask(&Request::EndGuide)
    }

    pub fn mode(&self) -> (Mode, Option<String>) {
        let latest = self.shared.latest();
        (latest.mode, latest.reason.clone())
    }

    /// What the safety process has set each output to.
    pub fn output_values(&self) -> Vec<(String, f64)> {
        self.shared.latest().values.clone()
    }

    fn ask(&self, request: &Request) -> Result<(), DeviceError> {
        let mut line = serde_json::to_vec(request).expect("requests are plain data");
        line.push(b'\n');
        let mut requests = self.shared.requests.lock().expect("no panic while locked");
        requests
            .write_all(&line)
            .and_then(|()| requests.flush())
            .map_err(|_| DeviceError::Lost("the safety process ended".into()))
    }
}

impl Shared {
    fn latest(&self) -> MutexGuard<'_, Latest> {
        self.latest
            .lock()
            .expect("no thread panics while it holds the lock")
    }
}

impl Drop for Shared {
    /// The safety process holds the arm and ends when its input closes.
    fn drop(&mut self) {
        if let Ok(child) = self.child.get_mut() {
            let _ = child.try_wait();
        }
    }
}

impl Latest {
    fn take(&mut self, report: Report) {
        match report {
            Report::Motors { motors } => self.motors = Some(motors),
            Report::Channels { outputs, inputs } => {
                self.outputs = outputs;
                self.inputs = inputs;
            }
            Report::Failed { reason } => self.lost = Some(reason),
            Report::Cycle {
                mode,
                reason,
                states,
                outputs,
                readings,
            } => {
                self.values = outputs;
                self.readings = readings;
                self.cycled = true;
                self.mode = mode;
                self.reason = reason;
                self.states = states;
            }
        }
    }
}

impl MotorBus for GuardedBus {
    fn scan(&mut self) -> Result<Vec<MotorInfo>, DeviceError> {
        let motors = self.shared.latest().motors.clone();
        motors.ok_or_else(|| DeviceError::Lost("no motor list has arrived".into()))
    }

    fn read(&mut self, id: &MotorId) -> Result<MotorState, DeviceError> {
        let latest = self.shared.latest();
        if let Some(reason) = &latest.lost {
            return Err(DeviceError::Lost(reason.clone()));
        }
        let state = latest.states.iter().find(|state| state.id == *id);
        state
            .cloned()
            .ok_or_else(|| DeviceError::UnknownMotor(id.0.clone()))
    }

    fn set_goal(&mut self, id: &MotorId, position: f64) -> Result<(), DeviceError> {
        // JSON has no way to write such a number, so it is refused here too.
        if !position.is_finite() {
            return Err(DeviceError::InvalidGoal(id.0.clone()));
        }
        self.ask(&Request::Goal {
            motor: id.clone(),
            position,
        })
    }

    fn set_caps(&mut self, id: &MotorId, speed: f64, torque: f64) -> Result<(), DeviceError> {
        self.ask(&Request::Caps {
            motor: id.clone(),
            speed,
            torque,
        })
    }

    /// The core may not switch torque. Hand guiding is a mode of its own.
    fn set_torque(&mut self, _: &MotorId, _: bool) -> Result<(), DeviceError> {
        Ok(())
    }
}

impl OutputBus for GuardedBus {
    fn outputs(&mut self) -> Result<Vec<OutputInfo>, DeviceError> {
        Ok(self.shared.latest().outputs.clone())
    }

    fn set_output(&mut self, id: &str, value: f64) -> Result<(), DeviceError> {
        if !self.shared.latest().outputs.iter().any(|o| o.id == id) {
            return Err(DeviceError::UnknownChannel(id.into()));
        }
        if !value.is_finite() {
            return Err(DeviceError::InvalidValue(id.into()));
        }
        self.ask(&Request::Set {
            output: id.into(),
            value,
        })
    }
}

impl InputBus for GuardedBus {
    fn inputs(&mut self) -> Result<Vec<InputInfo>, DeviceError> {
        Ok(self.shared.latest().inputs.clone())
    }

    fn read_input(&mut self, id: &str) -> Result<Reading, DeviceError> {
        let latest = self.shared.latest();
        if let Some(reason) = &latest.lost {
            return Err(DeviceError::Lost(reason.clone()));
        }
        let reading = latest.readings.iter().find(|reading| reading.id == id);
        reading
            .cloned()
            .ok_or_else(|| DeviceError::UnknownChannel(id.into()))
    }
}
