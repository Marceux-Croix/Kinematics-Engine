//! Checks every request and watches every reading.

use crate::{
    Limits,
    hand::Hand,
    inputs::Inputs,
    messages::{Mode, Request},
    outputs::Outputs,
};
use device::{
    DeviceError, InputBus, InputInfo, MotorBus, MotorId, MotorInfo, MotorState, OutputBus,
    OutputInfo, Reading,
};
use std::time::Duration;

/// Bad readings in a row that stop the arm. One alone may be a bad reading.
const STRIKES: u32 = 2;
/// Slower than this (radians per second) counts as standing still.
const STILL: f64 = 0.02;
/// Being this far from the goal while standing still means that something blocks.
const BLOCKED: f64 = 0.05;
/// Time that a motor has to start moving toward a new goal.
const START_CYCLES: u32 = 12;

pub struct Guard {
    bus: Box<dyn MotorBus>,
    limits: Limits,
    motors: Vec<Watched>,
    outputs: Option<Outputs>,
    inputs: Option<Inputs>,
    mode: Mode,
    reason: Option<String>,
    last_word: Duration,
}

struct Watched {
    info: MotorInfo,
    goal: Option<f64>,
    state: Option<MotorState>,
    strikes: u32,
    since_goal: u32,
    speed: f64,
    torque: f64,
    hand: Hand,
}

impl Guard {
    /// Finds the motors and writes the limits into them. The arm starts locked.
    pub fn new(mut bus: Box<dyn MotorBus>, limits: Limits) -> Result<Self, DeviceError> {
        let mut motors = vec![];
        for info in bus.scan()? {
            let speed = limits.speed.min(info.max_speed);
            bus.set_caps(&info.id, speed, limits.torque)?;
            motors.push(Watched {
                speed,
                torque: limits.torque,
                info,
                goal: None,
                state: None,
                strikes: 0,
                since_goal: 0,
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
    pub fn with_channels(
        mut self,
        outputs: Box<dyn OutputBus>,
        inputs: Box<dyn InputBus>,
    ) -> Result<Self, DeviceError> {
        self.outputs = Some(Outputs::new(outputs)?);
        self.inputs = Some(Inputs::new(inputs)?);
        Ok(self)
    }

    pub fn outputs(&self) -> Vec<OutputInfo> {
        self.outputs.as_ref().map_or(vec![], Outputs::infos)
    }

    pub fn inputs(&self) -> Vec<InputInfo> {
        self.inputs.as_ref().map_or(vec![], Inputs::infos)
    }

    pub fn output_values(&self) -> Vec<(String, f64)> {
        self.outputs.as_ref().map_or(vec![], Outputs::values)
    }

    pub fn readings(&self) -> Vec<Reading> {
        self.inputs.as_ref().map_or(vec![], Inputs::readings)
    }

    pub fn motors(&self) -> Vec<MotorInfo> {
        self.motors.iter().map(|motor| motor.info.clone()).collect()
    }

    pub fn mode(&self) -> Mode {
        self.mode
    }

    pub fn reason(&self) -> Option<&str> {
        self.reason.as_deref()
    }

    pub fn states(&self) -> Vec<MotorState> {
        self.motors.iter().filter_map(|m| m.state.clone()).collect()
    }

    /// `now` is the time since the process started.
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

    /// Reads every motor once and stops the arm when something is wrong.
    pub fn cycle(&mut self, now: Duration) {
        let mut trouble = None;
        let guiding = self.mode == Mode::Guiding;
        for motor in &mut self.motors {
            let fault = match self.bus.read(&motor.info.id) {
                Ok(state) => {
                    let mut fault = motor.check(&state, &self.limits);
                    if guiding && let Some(position) = state.position {
                        let speed = state.velocity.unwrap_or_default().abs();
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
            motor.since_goal = motor.since_goal.saturating_add(1);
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

    /// Puts every output at rest and holds every motor where it is. A device that
    /// fails does not keep the others from being told.
    pub fn stop(&mut self, reason: &str) {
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
            let torque = self.limits.holding_torque;
            let _ = self.bus.set_caps(id, motor.speed, torque);
        }
    }

    /// Lets a person move the arm. Only an arm that stands still may change over.
    fn start_guiding(&mut self) -> Result<(), DeviceError> {
        if self.mode != Mode::Ready || self.is_moving() {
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

    fn end_guiding(&mut self) {
        if self.mode == Mode::Guiding {
            self.stop("Hand guiding ended.");
            self.mode = Mode::Locked;
            self.reason = None;
        }
    }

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

    /// A goal is ignored unless the arm is ready, and is cut to the motor's range
    /// and to one step from where the motor is.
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
        if motor.goal != Some(goal) {
            motor.since_goal = 0;
        }
        motor.goal = Some(goal);
        self.bus.set_goal(id, goal)
    }

    /// Like a goal, a value is ignored unless the machine is ready.
    fn set_output(&mut self, id: &str, value: f64, now: Duration) -> Result<(), DeviceError> {
        if self.mode != Mode::Ready {
            return Ok(());
        }
        match &mut self.outputs {
            Some(outputs) => outputs.want(id, value, now),
            None => Err(DeviceError::UnknownChannel(id.into())),
        }
    }

    fn lower_caps(&mut self, id: &MotorId, speed: f64, torque: f64) -> Result<(), DeviceError> {
        if !speed.is_finite() || !torque.is_finite() {
            return Err(DeviceError::InvalidGoal(id.0.clone()));
        }
        let limits = self.limits;
        let ready = self.mode == Mode::Ready;
        let motor = find(&mut self.motors, id)?;
        motor.speed = speed.clamp(0.0, limits.speed.min(motor.info.max_speed));
        motor.torque = torque.clamp(0.0, limits.torque);
        let (speed, torque) = (motor.speed, motor.torque);
        if ready {
            self.bus.set_caps(id, speed, torque)?;
        }
        Ok(())
    }

    fn is_moving(&self) -> bool {
        self.motors.iter().any(|motor| {
            let speed = motor.state.as_ref().and_then(|state| state.velocity);
            speed.is_some_and(|speed| speed.abs() > STILL)
        })
    }
}

fn find<'a>(motors: &'a mut [Watched], id: &MotorId) -> Result<&'a mut Watched, DeviceError> {
    let motor = motors.iter_mut().find(|motor| motor.info.id == *id);
    motor.ok_or_else(|| DeviceError::UnknownMotor(id.0.clone()))
}

impl Watched {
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
        let still = state.velocity.is_some_and(|speed| speed.abs() < STILL);
        let far = |goal: f64| state.position.is_some_and(|p| (p - goal).abs() > BLOCKED);
        if self.since_goal > START_CYCLES && still && self.goal.is_some_and(far) {
            return Some(format!("Motor {id} does not reach its goal."));
        }
        None
    }
}
