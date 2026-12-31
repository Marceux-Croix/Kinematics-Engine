//! The side of the core (the main program): `GuardedBus` starts the safety process and offers the
//! motor, output and input traits. A call that changes something is only a request: the safety
//! process may cut it or ignore it.

use crate::{
    counts::Counts,
    messages::{Mode, Report, Request},
};
use device::{
    DeviceError, InputBus, InputInfo, MotorBus, MotorId, MotorInfo, MotorState, OutputBus,
    OutputInfo, Reading,
};
use std::{
    io::{BufRead, BufReader, Write},
    process::{Child, ChildStdin, Command, Stdio},
    sync::{Arc, Condvar, Mutex, MutexGuard},
    thread,
    time::{Duration, Instant},
};

/// A connection to the safety process. Clones share the process.
#[derive(Clone)]
pub struct GuardedBus {
    shared: Arc<Shared>,
}

/// What all clones share. Dropping it ends the process.
struct Shared {
    child: Mutex<Child>,
    /// Standard input of the process. `None` only while this is dropped.
    requests: Mutex<Option<ChildStdin>>,
    news: Arc<News>,
    counts: Mutex<Counts>,
}

/// What the process reports. The thread that listens to the process holds only this, so that it
/// does not keep the input of the process open.
struct News {
    /// The last that the process reported.
    latest: Mutex<Latest>,
    /// Signaled after each report and when the process ends.
    arrived: Condvar,
}

/// The newest content of the reports.
struct Latest {
    /// `None` until the motor list has arrived.
    motors: Option<Vec<MotorInfo>>,
    states: Vec<MotorState>,
    outputs: Vec<OutputInfo>,
    inputs: Vec<InputInfo>,
    /// What each output is set to.
    values: Vec<(String, f64)>,
    readings: Vec<Reading>,
    /// Whether at least one cycle report has arrived.
    cycled: bool,
    mode: Mode,
    reason: Option<String>,
    /// Why the process can no longer be used.
    lost: Option<String>,
}

/// Longest wait for the safety process to report its motors and a first cycle. The search for real
/// motors tries every protocol and line speed, which takes about 12 seconds on a port without any.
const START_TIME: Duration = Duration::from_secs(30);
/// Longest wait for the safety process to end after its input closed. It needs one control cycle,
/// and a driver plugin gets half a second to put its devices at rest.
const END_TIME: Duration = Duration::from_secs(1);

impl GuardedBus {
    /// Starts the safety process with the given command and waits until it has reported. Fails with
    /// `DeviceError::Lost` when the command does not run, the devices cannot be used, or nothing
    /// arrives within 30 seconds.
    pub fn start(mut command: Command) -> Result<Self, DeviceError> {
        let lost = |error: std::io::Error| DeviceError::Lost(error.to_string());
        // Ctrl-C and a closed terminal end every process of the group at once. The safety process must
        // outlive the core, to stop the motors.
        #[cfg(unix)]
        std::os::unix::process::CommandExt::process_group(&mut command, 0);
        #[cfg(windows)]
        {
            const CREATE_NEW_PROCESS_GROUP: u32 = 0x200;
            std::os::windows::process::CommandExt::creation_flags(
                &mut command,
                CREATE_NEW_PROCESS_GROUP,
            );
        }
        let mut child = command
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .map_err(lost)?;
        let requests = child.stdin.take().expect("input is piped");
        let reports = BufReader::new(child.stdout.take().expect("output is piped"));
        let news = Arc::new(News {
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
            arrived: Condvar::new(),
        });
        let listener = news.clone();
        thread::spawn(move || {
            for line in reports.lines().map_while(Result::ok) {
                if let Ok(report) = serde_json::from_str(&line) {
                    listener.latest().take(report);
                    listener.arrived.notify_all();
                }
            }
            let mut latest = listener.latest();
            let ended = || "the safety process ended".into();
            latest.lost.get_or_insert_with(ended);
            listener.arrived.notify_all();
        });
        let bus = Self {
            shared: Arc::new(Shared {
                child: Mutex::new(child),
                requests: Mutex::new(Some(requests)),
                news,
                counts: Mutex::default(),
            }),
        };
        let waiting = |latest: &mut Latest| {
            latest.lost.is_none() && (latest.motors.is_none() || !latest.cycled)
        };
        let news = &bus.shared.news;
        let (latest, timeout) = news
            .arrived
            .wait_timeout_while(news.latest(), START_TIME, waiting)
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

    /// Shows that the core still runs. Must be called at least every 100 ms while the arm moves or
    /// an output is away from rest, or the machine stops.
    pub fn say_alive(&self) -> Result<(), DeviceError> {
        self.ask(&Request::Alive)
    }

    /// Unlocks the machine. Call this only when a person has just confirmed that the area is clear.
    pub fn area_is_clear(&self) -> Result<(), DeviceError> {
        self.ask(&Request::AreaIsClear)
    }

    /// Asks the safety process to stop the machine.
    pub fn stop(&self) -> Result<(), DeviceError> {
        self.ask(&Request::Stop)
    }

    /// Lets a person move the arm by hand. Call this only when a person asked. Works only when the
    /// machine is ready and at rest.
    pub fn guide(&self) -> Result<(), DeviceError> {
        self.ask(&Request::Guide)
    }

    /// Ends hand guiding. The machine then locks.
    pub fn end_guide(&self) -> Result<(), DeviceError> {
        self.ask(&Request::EndGuide)
    }

    /// Returns the last reported mode, and why the machine stopped.
    pub fn mode(&self) -> (Mode, Option<String>) {
        let latest = self.shared.news.latest();
        (latest.mode, latest.reason.clone())
    }

    /// Corrects the count of a motor that only counts its steps: its position is larger by `by`
    /// radians than it said so far. Nothing moves. All clones see the new position. Call it only
    /// while the motor rests, and when a camera or a person has shown where it stands. Fails for a
    /// motor that measures its position, because that one is right.
    pub fn correct_count(&self, id: &MotorId, by: f64) -> Result<(), DeviceError> {
        let latest = self.shared.news.latest();
        let mut motors = latest.motors.iter().flatten();
        if !motors.any(|motor| motor.id == *id && motor.counts_position) {
            return Err(DeviceError::UnknownMotor(id.0.clone()));
        }
        if !by.is_finite() {
            return Err(DeviceError::InvalidGoal(id.0.clone()));
        }
        self.shared.counts().correct(id, by);
        Ok(())
    }

    /// Returns what the safety process has set each output to, as (id, value).
    pub fn output_values(&self) -> Vec<(String, f64)> {
        self.shared.news.latest().values.clone()
    }

    /// Writes one request as a JSON line. Fails with `DeviceError::Lost` when the process has
    /// ended. There is no answer to a single request.
    fn ask(&self, request: &Request) -> Result<(), DeviceError> {
        let mut line = serde_json::to_vec(request).expect("requests are plain data");
        line.push(b'\n');
        let ended = || DeviceError::Lost("the safety process ended".into());
        let mut requests = self.shared.requests.lock().expect("no panic while locked");
        let requests = requests.as_mut().ok_or_else(ended)?;
        requests
            .write_all(&line)
            .and_then(|()| requests.flush())
            .map_err(|_| ended())
    }
}

impl Shared {
    /// Locks and returns the corrections of the counts.
    fn counts(&self) -> MutexGuard<'_, Counts> {
        self.counts.lock().expect("no panic while locked")
    }
}

impl News {
    /// Locks and returns the newest reports.
    fn latest(&self) -> MutexGuard<'_, Latest> {
        self.latest
            .lock()
            .expect("no thread panics while it holds the lock")
    }
}

impl Drop for Shared {
    // The closed input tells the safety process that the core is gone: it holds the arm and ends by
    // itself. It is never killed, because it must finish that. The wait clears it from the process
    // table of the system.
    fn drop(&mut self) {
        if let Ok(requests) = self.requests.get_mut() {
            *requests = None;
        }
        if let Ok(child) = self.child.get_mut() {
            let start = Instant::now();
            while matches!(child.try_wait(), Ok(None)) && start.elapsed() < END_TIME {
                thread::sleep(Duration::from_millis(5));
            }
        }
    }
}

impl Latest {
    /// Stores the content of one report.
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
        let motors = self.shared.news.latest().motors.clone();
        let motors = motors.ok_or_else(|| DeviceError::Lost("no motor list has arrived".into()))?;
        let counts = self.shared.counts();
        let motors = motors.into_iter().map(|motor| counts.ranged(motor));
        Ok(motors.collect())
    }

    fn read(&mut self, id: &MotorId) -> Result<MotorState, DeviceError> {
        let latest = self.shared.news.latest();
        if let Some(reason) = &latest.lost {
            return Err(DeviceError::Lost(reason.clone()));
        }
        let state = latest.states.iter().find(|state| state.id == *id);
        let state = state
            .cloned()
            .ok_or_else(|| DeviceError::UnknownMotor(id.0.clone()))?;
        Ok(self.shared.counts().placed(state))
    }

    fn set_goal(&mut self, id: &MotorId, position: f64) -> Result<(), DeviceError> {
        // JSON has no way to write such a number, so it is refused here too.
        if !position.is_finite() {
            return Err(DeviceError::InvalidGoal(id.0.clone()));
        }
        let position = self.shared.counts().count(id, position);
        self.ask(&Request::Goal {
            motor: id.clone(),
            position,
        })
    }

    fn set_caps(&mut self, id: &MotorId, speed: f64, torque: f64) -> Result<(), DeviceError> {
        // As with a goal: the safety process could not read such a request.
        if !speed.is_finite() || !torque.is_finite() {
            return Err(DeviceError::InvalidGoal(id.0.clone()));
        }
        self.ask(&Request::Caps {
            motor: id.clone(),
            speed,
            torque,
        })
    }

    /// Does nothing: the core may not switch torque. Hand guiding is a mode of its own.
    fn set_torque(&mut self, _: &MotorId, _: bool) -> Result<(), DeviceError> {
        Ok(())
    }
}

impl OutputBus for GuardedBus {
    fn outputs(&mut self) -> Result<Vec<OutputInfo>, DeviceError> {
        Ok(self.shared.news.latest().outputs.clone())
    }

    fn set_output(&mut self, id: &str, value: f64) -> Result<(), DeviceError> {
        if !self.shared.news.latest().outputs.iter().any(|o| o.id == id) {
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
        Ok(self.shared.news.latest().inputs.clone())
    }

    fn read_input(&mut self, id: &str) -> Result<Reading, DeviceError> {
        let latest = self.shared.news.latest();
        if let Some(reason) = &latest.lost {
            return Err(DeviceError::Lost(reason.clone()));
        }
        let reading = latest.readings.iter().find(|reading| reading.id == id);
        reading
            .cloned()
            .ok_or_else(|| DeviceError::UnknownChannel(id.into()))
    }
}
