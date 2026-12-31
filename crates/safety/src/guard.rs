//! The rules of the safety process: `Guard` checks every request and watches every reading.
//!
//! Its state is a `Mode`: `Locked` at the start, `Ready` after a person confirms that the area is
//! clear, `Guiding` while a person moves the arm by hand, and `Stopped` after a stop or a fault. A
//! stop is possible from every mode. `Ready` is reached again only by a new confirmation.

use crate::{
    Limits,
    hand::Hand,
    inputs::Inputs,
    messages::{Mode, Request},
    outputs::Outputs,
    pace::Pace,
    stall::Stall,
};
use device::{
    DeviceError, InputBus, InputInfo, MotorBus, MotorId, MotorInfo, MotorState, OutputBus,
    OutputInfo, Reading,
};
use std::time::Duration;

/// Bad readings in a row that stop the arm. One alone may be a bad reading.
const STRIKES: u32 = 2;
/// A motor slower than this (radians per second) counts as standing still.
const STILL: f64 = 0.02;

/// Owns the motors, outputs and inputs, and applies `Limits` to all that is asked of them.
pub struct Guard {
    bus: Box<dyn MotorBus>,
    limits: Limits,
    motors: Vec<Watched>,
    outputs: Option<Outputs>,
    inputs: Option<Inputs>,
    mode: Mode,
    reason: Option<String>,
    /// When the last request arrived, as time since the process started.
    last_word: Duration,
}

/// One motor and what the guard remembers about it.
struct Watched {
    info: MotorInfo,
    /// The goal that was last sent. `None` after a stop or while guiding.
    goal: Option<f64>,
    /// The last reading.
    state: Option<MotorState>,
    /// Bad readings in a row.
    strikes: u32,
    /// Its speed from the measured positions, for a motor that reports none.
    pace: Pace,
    /// Whether it moves when it is told to.
    stall: Stall,
    /// Speed cap in use, in radians per second.
    speed: f64,
    /// Torque cap while ready, as a fraction of rated torque.
    torque: f64,
    /// Used only while guiding.
    hand: Hand,
}

impl Guard {
    /// Scans the motors and writes the speed and torque caps into them. The guard starts in
    /// `Mode::Locked`, so nothing moves.
    ///
    /// Fails when the scan or a cap fails.
    pub fn new(mut bus: Box<dyn MotorBus>, limits: Limits) -> Result<Self, DeviceError> {
        let mut motors = vec![];
        for info in bus.scan()? {
            let (speed, torque) = limits.most(&info);
            bus.set_caps(&info.id, speed, torque)?;
            motors.push(Watched {
                speed,
                torque,
                info,
                goal: None,
                state: None,
                strikes: 0,
                pace: Pace::default(),
                stall: Stall::default(),
                hand: Hand::default(),
            });
        }
        Ok(Self {
            bus,
            limits,
            motors,
            outputs: None,
            inputs: None,
            mode: Mode::Locked,
            reason: None,
            last_word: Duration::ZERO,
        })
    }

    /// Adds the other outputs and inputs of the machine. Every output is put at rest.
    ///
    /// Fails when a list or a setting fails, or when the facts of an output make no sense.
    pub fn with_channels(
        mut self,
        outputs: Box<dyn OutputBus>,
        inputs: Box<dyn InputBus>,
    ) -> Result<Self, DeviceError> {
        self.outputs = Some(Outputs::new(outputs)?);
        self.inputs = Some(Inputs::new(inputs)?);
        Ok(self)
    }

    /// Returns the facts of every output. Empty without `with_channels`.
    pub fn outputs(&self) -> Vec<OutputInfo> {
        self.outputs.as_ref().map_or(vec![], Outputs::infos)
    }

    /// Returns the facts of every input. Empty without `with_channels`.
    pub fn inputs(&self) -> Vec<InputInfo> {
        self.inputs.as_ref().map_or(vec![], Inputs::infos)
    }

    /// Returns what each output is set to, as (id, value). An output whose last setting failed is
    /// left out.
    pub fn output_values(&self) -> Vec<(String, f64)> {
        self.outputs.as_ref().map_or(vec![], Outputs::values)
    }

    /// Returns the newest reading of each input that was read.
    pub fn readings(&self) -> Vec<Reading> {
        self.inputs.as_ref().map_or(vec![], Inputs::readings)
    }

    /// Returns the facts of every motor.
    pub fn motors(&self) -> Vec<MotorInfo> {
        self.motors.iter().map(|motor| motor.info.clone()).collect()
    }

    /// Returns the present mode.
    pub fn mode(&self) -> Mode {
        self.mode
    }

    /// Returns why the machine stopped, in words for the user. `None` when it was not stopped, or
    /// after a new confirmation.
    pub fn reason(&self) -> Option<&str> {
        self.reason.as_deref()
    }

    /// Returns the last reading of each motor that was read at least once.
    pub fn states(&self) -> Vec<MotorState> {
        self.motors.iter().filter_map(|m| m.state.clone()).collect()
    }

    /// Carries out one request. A request that fails stops the machine. Every request counts as a
    /// sign of life of the core. `now` is the time since the process started.
    pub fn obey(&mut self, request: Request, now: Duration) {
        self.last_word = now;
        let result = match request {
            Request::Alive => Ok(()),
            Request::AreaIsClear => self.unlock(),
            Request::Goal { motor, position } => self.set_goal(&motor, position),
            Request::Caps {
                motor,
                speed,
                torque,
            } => self.lower_caps(&motor, speed, torque),
            Request::Set { output, value } => self.set_output(&output, value, now),
            Request::Stop => {
                self.stop("Stop was pressed.");
                Ok(())
            }
            Request::Guide => self.start_guiding(),
            Request::EndGuide => {
                self.end_guiding();
                Ok(())
            }
        };
        if let Err(error) = result {
            self.stop(&error.to_string());
        }
    }

    /// Runs one control cycle: reads every motor and each input that is due, sends the outputs that
    /// are due, moves the goals of a guided arm, and stops on a fault or when the core is silent.
    ///
    /// `now` is the time since the process started.
    pub fn cycle(&mut self, now: Duration) {
        let mut trouble = None;
        let guiding = self.mode == Mode::Guiding;
        for motor in &mut self.motors {
            let fault = match self.bus.read(&motor.info.id) {
                Ok(state) => {
                    if let Some(position) = state.position {
                        motor.pace.add(state.time, position);
                        motor.stall.watch(position, motor.goal);
                    }
                    let mut fault = motor.check(&state, &self.limits);
                    if guiding && let Some(position) = state.position {
                        let speed = state.velocity.map(f64::abs).or(motor.pace.latest());
                        let speed = speed.unwrap_or_default();
                        if speed > self.limits.guiding_speed {
                            fault = Some("The machine moved too fast in your hand.".into());
                        } else if let Some(goal) = motor.hand.follow(position) {
                            let [low, high] = motor.info.range;
                            let told = self.bus.set_goal(&motor.info.id, goal.clamp(low, high));
                            fault = fault.or(told.err().map(|error| error.to_string()));
                        }
                    }
                    motor.state = Some(state);
                    fault
                }
                Err(error) => Some(error.to_string()),
            };
            motor.strikes = if fault.is_some() {
                motor.strikes + 1
            } else {
                0
            };
            if motor.strikes >= STRIKES {
                trouble = trouble.or(fault);
            }
        }
        if let Some(inputs) = &mut self.inputs {
            trouble = trouble.or(inputs.read(now, STRIKES));
        }
        if let Some(outputs) = &mut self.outputs
            && let Err(error) = outputs.send(now)
        {
            trouble = trouble.or(Some(error.to_string()));
        }
        let silent = now.saturating_sub(self.last_word) > self.limits.silence;
        let busy = self.is_moving() || self.outputs.as_ref().is_some_and(Outputs::is_active);
        if silent && busy {
            trouble = trouble.or(Some("The main program stopped answering.".into()));
        }
        if let Some(reason) = trouble.filter(|_| self.mode != Mode::Stopped) {
            self.stop(&reason);
        }
    }

    /// Puts every output at rest, holds every motor where it is with the holding torque, and enters
    /// `Mode::Stopped`. `reason` is shown to the user.
    ///
    /// A device that fails does not keep the others from being told.
    pub fn stop(&mut self, reason: &str) {
        self.bus.halt();
        if let Some(outputs) = &mut self.outputs {
            outputs.rest();
        }
        self.mode = Mode::Stopped;
        self.reason = Some(reason.into());
        for motor in &mut self.motors {
            motor.goal = None;
            let id = &motor.info.id;
            let here = self.bus.read(id).ok().and_then(|state| state.position);
            let last = motor.state.as_ref().and_then(|state| state.position);
            if let Some(position) = here.or(last) {
                let _ = self.bus.set_goal(id, position);
            }
        }
        // Caps only after every motor has its goal: a real motor confirms them, and the others would
        // go on for that time.
        for motor in &self.motors {
            let torque = self.limits.holding_torque;
            let _ = self.bus.set_caps(&motor.info.id, motor.speed, torque);
        }
    }

    /// Lets a person move the arm: low torque, and every output at rest. Does nothing unless the
    /// machine is ready and stands still. Stops a machine with a motor that only counts its steps:
    /// it does not feel a hand, and its count would be wrong afterward. Fails when a motor gives no position or takes no setting.
    fn start_guiding(&mut self) -> Result<(), DeviceError> {
        if self.mode != Mode::Ready || self.is_moving() {
            return Ok(());
        }
        let counts = |motor: &&Watched| motor.info.counts_position;
        if let Some(motor) = self.motors.iter().find(counts) {
            let id = &motor.info.id;
            let reason =
                format!("Motor {id} cannot be moved by hand, because it counts its steps.");
            self.stop(&reason);
            return Ok(());
        }
        for motor in &mut self.motors {
            let id = &motor.info.id;
            let Some(position) = self.bus.read(id)?.position else {
                return Err(DeviceError::Lost(format!("motor {id} gives no position")));
            };
            motor.goal = None;
            motor.hand = Hand::at(position);
            self.bus.set_goal(id, position)?;
            self.bus.set_caps(
                id,
                self.limits.guiding_speed.min(motor.info.max_speed),
                self.limits.guiding_torque,
            )?;
        }
        // A person is about to touch the machine.
        if let Some(outputs) = &mut self.outputs {
            outputs.rest();
        }
        self.mode = Mode::Guiding;
        Ok(())
    }

    /// Holds the arm where the person left it and locks it until the area is confirmed clear. Does
    /// nothing outside `Mode::Guiding`.
    fn end_guiding(&mut self) {
        if self.mode == Mode::Guiding {
            self.stop("Hand guiding ended.");
            self.mode = Mode::Locked;
            self.reason = None;
        }
    }

    /// Enters `Mode::Ready` and restores the caps of every motor. Does nothing while guiding.
    fn unlock(&mut self) -> Result<(), DeviceError> {
        if self.mode == Mode::Guiding {
            return Ok(());
        }
        for motor in &mut self.motors {
            motor.strikes = 0;
            self.bus
                .set_caps(&motor.info.id, motor.speed, motor.torque)?;
        }
        self.mode = Mode::Ready;
        self.reason = None;
        Ok(())
    }

    /// Sends a goal, cut to one `Limits::step` from where the motor is and then to the motor's
    /// range. A goal is ignored unless the machine is ready. Fails for an unknown motor, a goal
    /// that is not a finite number, or a motor that gives no position.
    fn set_goal(&mut self, id: &MotorId, position: f64) -> Result<(), DeviceError> {
        if self.mode != Mode::Ready {
            return Ok(());
        }
        if !position.is_finite() {
            return Err(DeviceError::InvalidGoal(id.0.clone()));
        }
        let step = self.limits.step;
        let motor = find(&mut self.motors, id)?;
        let here = self.bus.read(id)?.position;
        let here =
            here.ok_or_else(|| DeviceError::Lost(format!("motor {id} gives no position")))?;
        let [low, high] = motor.info.range;
        let goal = position.clamp(here - step, here + step).clamp(low, high);
        motor.goal = Some(goal);
        self.bus.set_goal(id, goal)
    }

    /// Asks for an output value, cut to the safe range. Like a goal, it is ignored unless the
    /// machine is ready. Fails for an unknown output or a value that is not a finite number.
    fn set_output(&mut self, id: &str, value: f64, now: Duration) -> Result<(), DeviceError> {
        if self.mode != Mode::Ready {
            return Ok(());
        }
        match &mut self.outputs {
            Some(outputs) => outputs.want(id, value, now),
            None => Err(DeviceError::UnknownChannel(id.into())),
        }
    }

    /// Sets the speed and torque caps of one motor, cut to the hard limits. It can also raise a cap
    /// that was lowered before. Outside `Mode::Ready` the caps are stored and written at the next
    /// confirmation.
    fn lower_caps(&mut self, id: &MotorId, speed: f64, torque: f64) -> Result<(), DeviceError> {
        if !speed.is_finite() || !torque.is_finite() {
            return Err(DeviceError::InvalidGoal(id.0.clone()));
        }
        let limits = self.limits;
        let ready = self.mode == Mode::Ready;
        let motor = find(&mut self.motors, id)?;
        let (most_speed, most_torque) = limits.most(&motor.info);
        motor.speed = speed.clamp(0.0, most_speed);
        motor.torque = torque.clamp(0.0, most_torque);
        let (speed, torque) = (motor.speed, motor.torque);
        if ready {
            self.bus.set_caps(id, speed, torque)?;
        }
        Ok(())
    }

    /// Whether any motor turned faster than `STILL` at its last reading. For a motor that reports no
    /// speed, the speed comes from its positions. A motor that was not read twice counts as still.
    fn is_moving(&self) -> bool {
        self.motors.iter().any(|motor| {
            let told = motor.state.as_ref().and_then(|state| state.velocity);
            let speed = told.map(f64::abs).or(motor.pace.speed());
            speed.is_some_and(|speed| speed > STILL)
        })
    }
}

/// Returns the motor with this id, or `DeviceError::UnknownMotor`.
fn find<'a>(motors: &'a mut [Watched], id: &MotorId) -> Result<&'a mut Watched, DeviceError> {
    let motor = motors.iter_mut().find(|motor| motor.info.id == *id);
    motor.ok_or_else(|| DeviceError::UnknownMotor(id.0.clone()))
}

impl Watched {
    /// Returns what is wrong with one reading, in words for the user, or `None`. The faults are: no
    /// position, too much load, too hot, and standing still away from the goal (see `Stall`). For a
    /// motor that counts its steps, the last one shows only a controller that sends no steps.
    fn check(&self, state: &MotorState, limits: &Limits) -> Option<String> {
        let id = &self.info.id;
        if self.info.reports_position && state.position.is_none_or(|p| !p.is_finite()) {
            return Some(format!("Motor {id} does not say where it is."));
        }
        if state.load.is_some_and(|load| load.abs() > limits.overload) {
            return Some(format!(
                "Motor {id} pushes too hard. Something may block it."
            ));
        }
        if state
            .temperature_celsius
            .is_some_and(|heat| heat > limits.temperature_celsius)
        {
            return Some(format!("Motor {id} is too hot. Let it cool."));
        }
        if self.stall.is_blocked() {
            return Some(format!("Motor {id} does not reach its goal."));
        }
        None
    }
}
